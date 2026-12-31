/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2019, Google Inc.
 * Copyright (C) 2024, Ideas on Board Oy
 *
 * Pipeline handler for the MediaTek MT6833 image processor
 *
 * The raw unit writes the sensor's picture in full and scaled down, with
 * statistics. The DIP turns the scaled raw picture into YUV.
 */

#include <algorithm>
#include <array>
#include <chrono>
#include <filesystem>
#include <map>
#include <memory>
#include <queue>
#include <set>
#include <string.h>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <vector>

#include <linux/media-bus-format.h>
#include <linux/media/mediatek/mt6833-isp.h>
#include <linux/v4l2-controls.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <libcamera/base/timer.h>
#include <libcamera/base/utils.h>

#include <libcamera/camera.h>
#include <libcamera/color_space.h>
#include <libcamera/control_ids.h>
#include <libcamera/formats.h>
#include <libcamera/framebuffer.h>
#include <libcamera/property_ids.h>
#include <libcamera/request.h>
#include <libcamera/stream.h>

#include <libcamera/ipa/core_ipa_interface.h>
#include <libcamera/ipa/mt6833_ipa_interface.h>
#include <libcamera/ipa/mt6833_ipa_proxy.h>

#include "libcamera/internal/camera.h"
#include "libcamera/internal/camera_lens.h"
#include "libcamera/internal/camera_sensor.h"
#include "libcamera/internal/camera_sensor_properties.h"
#include "libcamera/internal/delayed_controls.h"
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/request.h"
#include "libcamera/internal/sysfs.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(MT6833)

namespace {

constexpr unsigned int kBufferCount = 4;

constexpr Size kYuvMinSize{ 320, 240 };
constexpr Size kYuvMaxSize{ 1920, 1440 };
constexpr Size kYuvDefaultSize{ 1440, 1080 };
constexpr unsigned int kYuvAlignWidth = 8;
constexpr unsigned int kYuvAlignHeight = 2;
constexpr unsigned int kStrideAlign = 16;

/* What the raw unit's scaler accepts as the part of the picture to use */
constexpr unsigned int kCropAlignWidth = 16;
constexpr unsigned int kCropAlignHeight = 4;

/* In one go, the lens would leave or hit its stop audibly. */
constexpr unsigned int kLensStep = 16;
constexpr std::chrono::milliseconds kLensStepDelay{ 10 };

/* Pads of the raw unit */
constexpr unsigned int kRawPadSink = 0;
constexpr unsigned int kRawPadFull = 1;
constexpr unsigned int kRawPadScaled = 2;
constexpr unsigned int kRawPadStats = 3;
constexpr unsigned int kRawPadToneMap = 4;
constexpr unsigned int kRawPadParams = 5;

struct RawFormat {
	PixelFormat pixelFormat;
	/* Between the raw unit and the DIP, for photos */
	uint32_t fullFourcc;
	/* Between the raw unit and the DIP */
	uint32_t scaledFourcc;
};

const std::map<unsigned int, RawFormat> kRawFormats = {
	{ MEDIA_BUS_FMT_SBGGR10_1X10, { formats::SBGGR10, V4L2_PIX_FMT_MTISP_SBGGR10,
					V4L2_PIX_FMT_MTISP_SBGGR10F } },
	{ MEDIA_BUS_FMT_SGBRG10_1X10, { formats::SGBRG10, V4L2_PIX_FMT_MTISP_SGBRG10,
					V4L2_PIX_FMT_MTISP_SGBRG10F } },
	{ MEDIA_BUS_FMT_SGRBG10_1X10, { formats::SGRBG10, V4L2_PIX_FMT_MTISP_SGRBG10,
					V4L2_PIX_FMT_MTISP_SGRBG10F } },
	{ MEDIA_BUS_FMT_SRGGB10_1X10, { formats::SRGGB10, V4L2_PIX_FMT_MTISP_SRGGB10,
					V4L2_PIX_FMT_MTISP_SRGGB10F } },
};

/* Buffers and progress of one request */
struct FrameInfo {
	unsigned int id;
	Request *request;

	FrameBuffer *scaled;
	FrameBuffer *stats;
	/* From the raw unit to the IPA, and to the DIP */
	FrameBuffer *toneMap;
	FrameBuffer *rawParams;
	FrameBuffer *dipParams;
	/* The last request's result, for the DIP to read */
	std::unique_ptr<FrameBuffer> previous;
	FrameBuffer *dipStats;
	/* Only with a photo */
	FrameBuffer *full;
	FrameBuffer *photoParams;
	std::unique_ptr<FrameBuffer> photoToneMap;

	bool usesToneMap;

	/* What the raw unit has finished */
	bool scaledReceived;
	bool fullReceived;
	bool statsReceived;
	bool toneMapReceived;

	bool rawParamsDone;
	bool dipParamsDone;
	bool previousDone;
	bool toneMapDone;
	bool dipStatsDone;
	bool scaledDone;
	bool fullDone;
	bool photoParamsDone;
	bool photoToneMapDone;
	bool metadataDone;
};

using Buffers = std::vector<std::unique_ptr<FrameBuffer>>;

/* Another buffer for the same memory, for a device to read */
std::unique_ptr<FrameBuffer> bufferForReading(const std::vector<FrameBuffer::Plane> &memory)
{
	auto buffer = std::make_unique<FrameBuffer>(memory);
	std::span<FrameMetadata::Plane> planes = buffer->_d()->metadata().planes();
	for (const auto &[i, plane] : utils::enumerate(memory))
		planes[i].bytesused = plane.length;

	return buffer;
}

} /* namespace */

class PipelineHandlerMT6833;

class MT6833CameraData : public Camera::Private
{
public:
	MT6833CameraData(PipelineHandler *pipe)
		: Camera::Private(pipe)
	{
		lensTimer_.timeout.connect(this, &MT6833CameraData::stepLens);
	}

	PipelineHandlerMT6833 *pipe();

	int init(MediaPad *sink);
	void updateControls();

	/* The DIP needs it, but not the sensor's raw pictures */
	bool toneMapActive() const { return yuvActive_ || photoActive_; }

	void queuePendingRequests();
	void cancelRequests();
	void startLens();
	void parkLens();
	unsigned int lensRestPosition() const;

	void frameStart(uint32_t sequence);
	void fullReady(FrameBuffer *buffer);
	void scaledReady(FrameBuffer *buffer);
	void statsReady(FrameBuffer *buffer);
	void toneMapReady(FrameBuffer *buffer);
	void phaseReady(FrameBuffer *buffer);
	void rawParamsReady(FrameBuffer *buffer);
	void dipInputReady(FrameBuffer *buffer);
	void dipOutputReady(FrameBuffer *buffer);
	void dipParamsReady(FrameBuffer *buffer);
	void dipPreviousReady(FrameBuffer *buffer);
	void dipToneMapReady(FrameBuffer *buffer);
	void dipStatsReady(FrameBuffer *buffer);
	void photoInputReady(FrameBuffer *buffer);
	void photoParamsReady(FrameBuffer *buffer);
	void photoToneMapReady(FrameBuffer *buffer);

	std::unique_ptr<CameraSensor> sensor_;
	unsigned int seninfPad_ = 0;
	std::unique_ptr<DelayedControls> delayedCtrls_;

	std::unique_ptr<ipa::mt6833::IPAProxyMT6833> ipa_;
	ControlInfoMap ipaControls_;

	Stream yuvStream_;
	Stream rawStream_;
	Stream photoStream_;
	bool yuvActive_ = false;
	bool rawActive_ = false;
	bool photoActive_ = false;

	bool running_ = false;
	bool phaseStarted_ = false;
	std::queue<Request *> pendingRequests_;
	std::map<unsigned int, FrameInfo> frames_;
	std::vector<FrameBuffer::Plane> lastOutput_;

private:
	int loadIPA();
	std::vector<uint8_t> readModuleData() const;

	std::unique_ptr<FrameBuffer> takePrevious(const FrameBuffer *output);
	FrameInfo *findFrame(FrameBuffer *buffer, FrameBuffer *FrameInfo::*member);
	void processRaw(FrameInfo *info);
	void startPreview(FrameInfo *info);
	void startPhoto(FrameInfo *info);
	void tryComplete(FrameInfo *info);

	void paramsComputed(unsigned int frame, unsigned int rawBytesUsed,
			    unsigned int dipBytesUsed, unsigned int photoBytesUsed,
			    bool usesPrevious, bool usesToneMap);
	void phaseProcessed(unsigned int bufferId);
	void metadataReady(unsigned int frame, const ControlList &metadata);
	void setSensorControls(const ControlList &sensorControls);
	void setLensPosition(unsigned int position);
	void stepLens();

	unsigned int lensPosition_ = 0;
	unsigned int lensTarget_ = 0;
	bool lensStarting_ = false;
	Timer lensTimer_;
};

class MT6833CameraConfiguration : public CameraConfiguration
{
public:
	MT6833CameraConfiguration(MT6833CameraData *data)
		: data_(data)
	{
	}

	Status validate() override;

	const V4L2SubdeviceFormat &sensorFormat() const { return sensorFormat_; }
	const Transform &combinedTransform() const { return combinedTransform_; }

private:
	MT6833CameraData *data_;

	V4L2SubdeviceFormat sensorFormat_;
	Transform combinedTransform_;
};

class PipelineHandlerMT6833 : public PipelineHandler
{
public:
	PipelineHandlerMT6833(CameraManager *manager)
		: PipelineHandler(manager)
	{
	}

	std::unique_ptr<CameraConfiguration>
	generateConfiguration(Camera *camera, std::span<const StreamRole> roles) override;
	int configure(Camera *camera, CameraConfiguration *config) override;

	int exportFrameBuffers(Camera *camera, Stream *stream,
			       std::vector<std::unique_ptr<FrameBuffer>> *buffers) override;

	int start(Camera *camera, const ControlList *controls) override;
	void stopDevice(Camera *camera) override;

	int queueRequestDevice(Camera *camera, Request *request) override;

	bool match(DeviceEnumerator *enumerator) override;

	/* The raw unit */
	std::unique_ptr<V4L2Subdevice> seninf_;
	std::unique_ptr<V4L2Subdevice> raw_;
	std::unique_ptr<V4L2VideoDevice> full_;
	std::unique_ptr<V4L2VideoDevice> scaled_;
	std::unique_ptr<V4L2VideoDevice> stats_;
	std::unique_ptr<V4L2VideoDevice> toneMap_;
	std::unique_ptr<V4L2VideoDevice> rawParams_;
	/* The sensor's pixels for phase detection, if there is a unit for them */
	std::unique_ptr<V4L2VideoDevice> phase_;
	Buffers phaseBuffers_;

	/* The DIP */
	std::unique_ptr<V4L2VideoDevice> dipInput_;
	std::unique_ptr<V4L2VideoDevice> dipOutput_;
	std::unique_ptr<V4L2VideoDevice> dipParams_;
	std::unique_ptr<V4L2VideoDevice> dipPrevious_;
	std::unique_ptr<V4L2VideoDevice> dipToneMap_;
	std::unique_ptr<V4L2VideoDevice> dipStats_;
	std::unique_ptr<V4L2VideoDevice> photoInput_;
	std::unique_ptr<V4L2VideoDevice> photoOutput_;
	std::unique_ptr<V4L2VideoDevice> photoParams_;
	std::unique_ptr<V4L2VideoDevice> photoToneMap_;

	std::queue<FrameBuffer *> freeScaled_;
	std::queue<FrameBuffer *> freeStats_;
	std::queue<FrameBuffer *> freeToneMap_;
	std::queue<FrameBuffer *> freeDipStats_;
	std::queue<FrameBuffer *> freeRawParams_;
	std::queue<FrameBuffer *> freeDipParams_;
	std::queue<FrameBuffer *> freeFull_;
	std::queue<FrameBuffer *> freePhotoParams_;

	void startPhase();

private:
	MT6833CameraData *cameraData(Camera *camera)
	{
		return static_cast<MT6833CameraData *>(camera->_d());
	}

	int selectSensor(const MT6833CameraData *data);
	int setLinks(bool full, bool scaled, bool toneMap);
	int configureScaled(const V4L2SubdeviceFormat &sensorFormat,
			    const StreamConfiguration &cfg);
	int configureFull(const V4L2SubdeviceFormat &sensorFormat);
	int configurePhoto(const V4L2SubdeviceFormat &sensorFormat,
			   const StreamConfiguration &cfg);

	int allocateBuffers(MT6833CameraData *data);
	void freeBuffers(MT6833CameraData *data);
	void connectSignals(MT6833CameraData *data);
	void disconnectSignals(MT6833CameraData *data);
	int startDevices(MT6833CameraData *data);
	void stopDevices();

	int createCamera(MediaPad *sink);

	std::shared_ptr<MediaDevice> rawMedia_;
	std::shared_ptr<MediaDevice> dipMedia_;

	Buffers scaledBuffers_;
	Buffers statsBuffers_;
	Buffers toneMapBuffers_;
	Buffers dipStatsBuffers_;
	Buffers rawParamsBuffers_;
	Buffers dipParamsBuffers_;
	Buffers fullBuffers_;
	Buffers photoParamsBuffers_;
	std::vector<IPABuffer> ipaBuffers_;
};

/* -----------------------------------------------------------------------------
 * Camera data
 */

PipelineHandlerMT6833 *MT6833CameraData::pipe()
{
	return static_cast<PipelineHandlerMT6833 *>(Camera::Private::pipe());
}

int MT6833CameraData::init(MediaPad *sink)
{
	MediaLink *link = sink->links()[0];

	sensor_ = CameraSensorFactoryBase::create(link->source()->entity());
	if (!sensor_)
		return -ENODEV;

	std::vector<unsigned int> codes = utils::map_keys(kRawFormats);
	if (std::none_of(codes.begin(), codes.end(), [&](unsigned int code) {
		    return !sensor_->sizes(code).empty();
	    })) {
		LOG(MT6833, Error)
			<< "No supported format of sensor " << sensor_->id();
		return -EINVAL;
	}

	seninfPad_ = sink->index();
	properties_ = sensor_->properties();

	const CameraSensorProperties::SensorDelays &delays = sensor_->sensorDelays();
	std::unordered_map<uint32_t, DelayedControls::ControlParams> params = {
		{ V4L2_CID_ANALOGUE_GAIN, { delays.gainDelay, false } },
		{ V4L2_CID_EXPOSURE, { delays.exposureDelay, false } },
	};
	delayedCtrls_ = std::make_unique<DelayedControls>(sensor_->device(), params);

	int ret = loadIPA();
	if (ret)
		return ret;

	updateControls();

	return 0;
}

int MT6833CameraData::loadIPA()
{
	ipa_ = pipe()->createIPA<ipa::mt6833::IPAProxyMT6833>(1, 1);
	if (!ipa_)
		return -ENOENT;

	ipa_->paramsComputed.connect(this, &MT6833CameraData::paramsComputed);
	ipa_->phaseProcessed.connect(this, &MT6833CameraData::phaseProcessed);
	ipa_->metadataReady.connect(this, &MT6833CameraData::metadataReady);
	ipa_->setSensorControls.connect(this, &MT6833CameraData::setSensorControls);
	ipa_->setLensPosition.connect(this, &MT6833CameraData::setLensPosition);

	/* The limits of the controls come from the largest format. */
	std::vector<unsigned int> codes = utils::map_keys(kRawFormats);
	V4L2SubdeviceFormat format = sensor_->getFormat(codes, sensor_->resolution());
	int ret = sensor_->setFormat(&format);
	if (ret)
		return ret;

	ipa::mt6833::IPAConfigInfo configInfo{};
	ret = sensor_->sensorInfo(&configInfo.sensorInfo);
	if (ret)
		return ret;
	configInfo.sensorControls = sensor_->controls();

	std::string tuningFile = ipa_->configurationFile(sensor_->model() + ".yaml",
							 "uncalibrated.yaml");
	ret = ipa_->init({ tuningFile, sensor_->model() }, configInfo, readModuleData(),
			 &ipaControls_);
	if (ret)
		LOG(MT6833, Error) << "Failed to initialise the IPA";

	return ret;
}

/* The module's memory chip is on the same bus as the sensor. */
std::vector<uint8_t> MT6833CameraData::readModuleData() const
{
	namespace fs = std::filesystem;

	const std::string bus = sysfs::charDevPath(sensor_->device()->deviceNode()) + "/device/..";
	std::error_code error;

	for (const fs::directory_entry &device : fs::directory_iterator(bus, error)) {
		for (const fs::directory_entry &entry : fs::directory_iterator(device, error)) {
			File file(entry.path() / "nvmem");
			if (entry.is_symlink() || !file.exists())
				continue;

			if (!file.open(File::OpenModeFlag::ReadOnly)) {
				LOG(MT6833, Warning) << "Can't read the module's memory chip: "
						     << strerror(-file.error());
				continue;
			}

			std::vector<uint8_t> data(std::max<ssize_t>(file.size(), 0));
			ssize_t size = file.read(data);
			data.resize(std::max<ssize_t>(size, 0));
			return data;
		}
	}

	return {};
}

void MT6833CameraData::updateControls()
{
	ControlInfoMap::Map controls;

	const auto &patterns = sensor_->testPatternModes();
	if (!patterns.empty()) {
		std::vector<ControlValue> values;
		for (auto pattern : patterns)
			values.emplace_back(static_cast<int32_t>(pattern));
		controls[&controls::draft::TestPatternMode] = ControlInfo(values);
	}

	for (const auto &[id, info] : ipaControls_)
		controls[id] = info;

	controlInfo_ = ControlInfoMap(std::move(controls), controls::controls);
}

FrameInfo *MT6833CameraData::findFrame(FrameBuffer *buffer, FrameBuffer *FrameInfo::*member)
{
	for (auto &[id, info] : frames_) {
		if (info.*member == buffer)
			return &info;
	}

	return nullptr;
}

/*
 * The application may already use or free the last buffer that it got, so the
 * DIP reads the same memory through a buffer of its own.
 */
std::unique_ptr<FrameBuffer> MT6833CameraData::takePrevious(const FrameBuffer *output)
{
	std::vector<FrameBuffer::Plane> last{ output->planes().begin(),
					      output->planes().end() };
	std::swap(last, lastOutput_);

	/* Reading and writing the same picture doesn't work. */
	if (last.empty() || (last[0].fd == lastOutput_[0].fd &&
			     last[0].offset == lastOutput_[0].offset))
		return nullptr;

	return bufferForReading(last);
}

void MT6833CameraData::queuePendingRequests()
{
	PipelineHandlerMT6833 *handler = pipe();

	auto take = [](std::queue<FrameBuffer *> &buffers) {
		FrameBuffer *buffer = buffers.front();
		buffers.pop();
		return buffer;
	};

	while (!pendingRequests_.empty()) {
		if (handler->freeStats_.empty() || handler->freeRawParams_.empty() ||
		    handler->freeDipParams_.empty() ||
		    (yuvActive_ && (handler->freeScaled_.empty() ||
				    handler->freeDipStats_.empty())) ||
		    (toneMapActive() && handler->freeToneMap_.empty()))
			return;

		Request *request = pendingRequests_.front();
		FrameBuffer *photo = request->findBuffer(&photoStream_);
		if (photo && (handler->freeFull_.empty() || handler->freePhotoParams_.empty()))
			return;
		pendingRequests_.pop();

		FrameInfo info{};
		info.id = request->sequence();
		info.request = request;
		info.stats = take(handler->freeStats_);
		info.rawParams = take(handler->freeRawParams_);
		info.dipParams = take(handler->freeDipParams_);
		if (yuvActive_)
			info.scaled = take(handler->freeScaled_);
		info.scaledDone = !yuvActive_;
		if (toneMapActive())
			info.toneMap = take(handler->freeToneMap_);
		info.toneMapReceived = !info.toneMap;
		/* Without a buffer for the result, the DIP has nothing to do. */
		FrameBuffer *output = request->findBuffer(&yuvStream_);
		info.dipParamsDone = !output;
		if (output)
			info.previous = takePrevious(output);
		info.previousDone = !info.previous;
		if (yuvActive_)
			info.dipStats = take(handler->freeDipStats_);
		info.dipStatsDone = !output;
		if (photo) {
			info.full = take(handler->freeFull_);
			info.photoParams = take(handler->freePhotoParams_);
		}
		info.fullDone = !photo;
		info.photoParamsDone = !photo;

		unsigned int id = info.id;
		unsigned int rawParams = info.rawParams->cookie();
		unsigned int dipParams = info.dipParams->cookie();
		unsigned int photoParams = photo ? info.photoParams->cookie() : 0;
		bool havePrevious = !!info.previous;
		frames_[id] = std::move(info);

		ipa_->queueRequest(id, request->controls());
		ipa_->computeParams(id, rawParams, dipParams, photoParams, havePrevious);
	}
}

/* Gives everything back that the stopped devices did not finish. */
void MT6833CameraData::cancelRequests()
{
	for (auto &[id, info] : frames_)
		pipe()->cancelRequest(info.request);
	frames_.clear();

	while (!pendingRequests_.empty()) {
		pipe()->cancelRequest(pendingRequests_.front());
		pendingRequests_.pop();
	}
}

void MT6833CameraData::tryComplete(FrameInfo *info)
{
	Request *request = info->request;

	if (request->hasPendingBuffers() || !info->rawParamsDone || !info->dipParamsDone ||
	    !info->toneMapReceived || !info->toneMapDone || !info->dipStatsDone ||
	    !info->photoToneMapDone ||
	    !info->previousDone || !info->scaledDone || !info->fullDone ||
	    !info->photoParamsDone || !info->metadataDone)
		return;

	PipelineHandlerMT6833 *handler = pipe();

	handler->freeStats_.push(info->stats);
	handler->freeRawParams_.push(info->rawParams);
	handler->freeDipParams_.push(info->dipParams);
	if (info->scaled)
		handler->freeScaled_.push(info->scaled);
	if (info->toneMap)
		handler->freeToneMap_.push(info->toneMap);
	if (info->dipStats)
		handler->freeDipStats_.push(info->dipStats);
	if (info->full) {
		handler->freeFull_.push(info->full);
		handler->freePhotoParams_.push(info->photoParams);
	}
	frames_.erase(info->id);

	pipe()->completeRequest(request);
	queuePendingRequests();
}

void MT6833CameraData::paramsComputed(unsigned int frame, unsigned int rawBytesUsed,
				      unsigned int dipBytesUsed, unsigned int photoBytesUsed,
				      bool usesPrevious, bool usesToneMap)
{
	auto it = frames_.find(frame);
	if (!running_ || it == frames_.end())
		return;

	FrameInfo &info = it->second;
	PipelineHandlerMT6833 *handler = pipe();

	info.dipParams->_d()->metadata().planes()[0].bytesused = dipBytesUsed;
	info.rawParams->_d()->metadata().planes()[0].bytesused = rawBytesUsed;
	if (!usesPrevious) {
		info.previous.reset();
		info.previousDone = true;
	}

	info.usesToneMap = usesToneMap;
	info.toneMapDone = !usesToneMap || !info.request->findBuffer(&yuvStream_);
	info.photoToneMapDone = !usesToneMap || !info.full;

	handler->rawParams_->queueBuffer(info.rawParams);
	handler->stats_->queueBuffer(info.stats);
	if (info.toneMap)
		handler->toneMap_->queueBuffer(info.toneMap);
	if (info.scaled)
		handler->scaled_->queueBuffer(info.scaled);
	if (FrameBuffer *full = info.request->findBuffer(&rawStream_))
		handler->full_->queueBuffer(full);
	if (info.full) {
		info.photoParams->_d()->metadata().planes()[0].bytesused = photoBytesUsed;
		handler->full_->queueBuffer(info.full);
	}
}

void MT6833CameraData::metadataReady(unsigned int frame, const ControlList &metadata)
{
	auto it = frames_.find(frame);
	if (!running_ || it == frames_.end())
		return;

	FrameInfo &info = it->second;
	info.request->_d()->metadata().merge(metadata);
	info.metadataDone = true;
	tryComplete(&info);
}

void MT6833CameraData::setSensorControls(const ControlList &sensorControls)
{
	delayedCtrls_->push(sensorControls);
}

/* A program that was killed leaves the lens where it was. */
void MT6833CameraData::startLens()
{
	if (!sensor_->focusLens())
		return;

	lensPosition_ = lensRestPosition();
	lensStarting_ = true;

	for (const MediaEntity *entity : sensor_->entity()->ancillaryEntities()) {
		if (entity->function() != MEDIA_ENT_F_LENS)
			continue;

		V4L2Subdevice subdev(entity);
		if (subdev.open())
			return;

		static constexpr std::array<uint32_t, 1> ids{ V4L2_CID_FOCUS_ABSOLUTE };
		const ControlList ctrls = subdev.getControls(ids);
		if (ctrls.contains(V4L2_CID_FOCUS_ABSOLUTE))
			lensPosition_ = ctrls.get(V4L2_CID_FOCUS_ABSOLUTE).get<int32_t>();
		return;
	}
}

void MT6833CameraData::setLensPosition(unsigned int position)
{
	CameraLens *lens = sensor_->focusLens();
	if (!lens || !running_)
		return;

	lensTarget_ = position;
	if (lensStarting_) {
		if (!lensTimer_.isRunning())
			stepLens();
		return;
	}

	lens->setFocusPosition(position);
	lensPosition_ = position;
}

/* On the way to the first position. Later moves are up to the autofocus. */
void MT6833CameraData::stepLens()
{
	if (lensPosition_ < lensTarget_)
		lensPosition_ += std::min(lensTarget_ - lensPosition_, kLensStep);
	else
		lensPosition_ -= std::min(lensPosition_ - lensTarget_, kLensStep);

	sensor_->focusLens()->setFocusPosition(lensPosition_);

	lensStarting_ = lensPosition_ != lensTarget_;
	if (lensStarting_)
		lensTimer_.start(kLensStepDelay);
}

/* Where the lens is without power */
unsigned int MT6833CameraData::lensRestPosition() const
{
	const ControlInfoMap &controls = sensor_->focusLens()->controls();

	return controls.at(V4L2_CID_FOCUS_ABSOLUTE).def().get<int32_t>();
}

/* Holding another position takes power. */
void MT6833CameraData::parkLens()
{
	CameraLens *lens = sensor_->focusLens();
	if (!lens)
		return;

	lensTimer_.stop();

	const unsigned int rest = lensRestPosition();
	while (lensPosition_ != rest) {
		if (lensPosition_ < rest)
			lensPosition_ += std::min(rest - lensPosition_, kLensStep);
		else
			lensPosition_ -= std::min(lensPosition_ - rest, kLensStep);
		lens->setFocusPosition(lensPosition_);
		std::this_thread::sleep_for(kLensStepDelay);
	}
}

void MT6833CameraData::frameStart(uint32_t sequence)
{
	if (running_ && !phaseStarted_) {
		phaseStarted_ = true;
		pipe()->startPhase();
	}

	if (running_)
		delayedCtrls_->applyControls(sequence);
}

void MT6833CameraData::fullReady(FrameBuffer *buffer)
{
	if (!running_)
		return;

	if (FrameInfo *info = findFrame(buffer, &FrameInfo::full)) {
		info->fullReceived = true;
		processRaw(info);
		return;
	}

	Request *request = buffer->request();
	auto it = frames_.find(request->sequence());

	pipe()->completeBuffer(request, buffer);
	if (it != frames_.end())
		tryComplete(&it->second);
}

void MT6833CameraData::scaledReady(FrameBuffer *buffer)
{
	FrameInfo *info = findFrame(buffer, &FrameInfo::scaled);
	if (!running_ || !info)
		return;

	info->scaledReceived = true;
	processRaw(info);
}

void MT6833CameraData::toneMapReady(FrameBuffer *buffer)
{
	FrameInfo *info = findFrame(buffer, &FrameInfo::toneMap);
	if (!running_ || !info)
		return;

	info->toneMapReceived = true;
	processRaw(info);
}

/* Everything that takes the raw unit's results also takes the tone map. */
void MT6833CameraData::processRaw(FrameInfo *info)
{
	if (!info->toneMapReceived)
		return;

	if (info->statsReceived) {
		info->statsReceived = false;
		ipa_->processStats(info->id, info->stats->cookie(),
				   info->toneMap ? info->toneMap->cookie() : 0,
				   delayedCtrls_->get(info->stats->metadata().sequence));
	}
	if (info->fullReceived) {
		info->fullReceived = false;
		startPhoto(info);
	}
	/* The last one, as it may complete the request and free the frame. */
	if (info->scaledReceived) {
		info->scaledReceived = false;
		startPreview(info);
	}
}

void MT6833CameraData::startPhoto(FrameInfo *info)
{
	PipelineHandlerMT6833 *handler = pipe();
	FrameBuffer *output = info->request->findBuffer(&photoStream_);

	/* No photo is better than one with an old or incomplete picture. */
	if (info->full->metadata().status != FrameMetadata::FrameSuccess) {
		output->_d()->cancel();
		pipe()->completeBuffer(info->request, output);
		info->fullDone = true;
		info->photoParamsDone = true;
		info->photoToneMapDone = true;
		return;
	}

	handler->photoParams_->queueBuffer(info->photoParams);
	if (info->usesToneMap) {
		std::span<const FrameBuffer::Plane> planes = info->toneMap->planes();
		info->photoToneMap = bufferForReading({ planes.begin(), planes.end() });
		handler->photoToneMap_->queueBuffer(info->photoToneMap.get());
	}
	handler->photoOutput_->queueBuffer(output);
	handler->photoInput_->queueBuffer(info->full);
}

void MT6833CameraData::startPreview(FrameInfo *info)
{
	PipelineHandlerMT6833 *handler = pipe();
	FrameBuffer *output = info->request->findBuffer(&yuvStream_);
	if (!output) {
		info->scaledDone = true;
		tryComplete(info);
		return;
	}

	handler->dipParams_->queueBuffer(info->dipParams);
	if (info->previous)
		handler->dipPrevious_->queueBuffer(info->previous.get());
	if (info->usesToneMap)
		handler->dipToneMap_->queueBuffer(info->toneMap);
	handler->dipStats_->queueBuffer(info->dipStats);
	handler->dipOutput_->queueBuffer(output);
	handler->dipInput_->queueBuffer(info->scaled);
}

void MT6833CameraData::phaseReady(FrameBuffer *buffer)
{
	if (!running_ || buffer->metadata().status == FrameMetadata::FrameCancelled)
		return;

	ipa_->processPhase(buffer->cookie());
}

void MT6833CameraData::phaseProcessed(unsigned int bufferId)
{
	if (!running_)
		return;

	for (const auto &buffer : pipe()->phaseBuffers_) {
		if (buffer->cookie() == bufferId)
			pipe()->phase_->queueBuffer(buffer.get());
	}
}

void MT6833CameraData::statsReady(FrameBuffer *buffer)
{
	FrameInfo *info = findFrame(buffer, &FrameInfo::stats);
	if (!running_ || !info)
		return;

	/* \todo The timestamp is the one of the frame's end. */
	info->request->_d()->metadata().set(controls::SensorTimestamp,
					    buffer->metadata().timestamp);

	info->statsReceived = true;
	processRaw(info);
}

void MT6833CameraData::rawParamsReady(FrameBuffer *buffer)
{
	FrameInfo *info = findFrame(buffer, &FrameInfo::rawParams);
	if (!running_ || !info)
		return;

	info->rawParamsDone = true;
	tryComplete(info);
}

void MT6833CameraData::dipInputReady(FrameBuffer *buffer)
{
	FrameInfo *info = findFrame(buffer, &FrameInfo::scaled);
	if (!running_ || !info)
		return;

	info->scaledDone = true;
	tryComplete(info);
}

void MT6833CameraData::dipOutputReady(FrameBuffer *buffer)
{
	/* Both have to complete in the order of the requests. */
	fullReady(buffer);
}

void MT6833CameraData::dipParamsReady(FrameBuffer *buffer)
{
	FrameInfo *info = findFrame(buffer, &FrameInfo::dipParams);
	if (!running_ || !info)
		return;

	info->dipParamsDone = true;
	tryComplete(info);
}

void MT6833CameraData::dipPreviousReady(FrameBuffer *buffer)
{
	auto it = std::find_if(frames_.begin(), frames_.end(), [&](const auto &frame) {
		return frame.second.previous.get() == buffer;
	});
	if (!running_ || it == frames_.end())
		return;

	it->second.previousDone = true;
	tryComplete(&it->second);
}

void MT6833CameraData::dipToneMapReady(FrameBuffer *buffer)
{
	FrameInfo *info = findFrame(buffer, &FrameInfo::toneMap);
	if (!running_ || !info)
		return;

	info->toneMapDone = true;
	tryComplete(info);
}

void MT6833CameraData::dipStatsReady(FrameBuffer *buffer)
{
	FrameInfo *info = findFrame(buffer, &FrameInfo::dipStats);
	if (!running_ || !info)
		return;

	const FrameMetadata &metadata = buffer->metadata();
	if (metadata.status == FrameMetadata::FrameSuccess)
		ipa_->processDipStats(buffer->cookie(), metadata.planes()[0].bytesused);

	info->dipStatsDone = true;
	tryComplete(info);
}

void MT6833CameraData::photoToneMapReady(FrameBuffer *buffer)
{
	auto it = std::find_if(frames_.begin(), frames_.end(), [&](const auto &frame) {
		return frame.second.photoToneMap.get() == buffer;
	});
	if (!running_ || it == frames_.end())
		return;

	it->second.photoToneMapDone = true;
	tryComplete(&it->second);
}

void MT6833CameraData::photoInputReady(FrameBuffer *buffer)
{
	FrameInfo *info = findFrame(buffer, &FrameInfo::full);
	if (!running_ || !info)
		return;

	info->fullDone = true;
	tryComplete(info);
}

void MT6833CameraData::photoParamsReady(FrameBuffer *buffer)
{
	FrameInfo *info = findFrame(buffer, &FrameInfo::photoParams);
	if (!running_ || !info)
		return;

	info->photoParamsDone = true;
	tryComplete(info);
}

/* -----------------------------------------------------------------------------
 * Configuration
 */

CameraConfiguration::Status MT6833CameraConfiguration::validate()
{
	const CameraSensor *sensor = data_->sensor_.get();
	Status status = Valid;

	if (config_.empty())
		return Invalid;

	Orientation requestedOrientation = orientation;
	combinedTransform_ = sensor->computeTransform(&orientation);
	if (orientation != requestedOrientation)
		status = Adjusted;

	/* The scaler covers all other sizes, so the sensor always runs in full. */
	std::vector<unsigned int> codes = utils::map_keys(kRawFormats);
	sensorFormat_ = sensor->getFormat(codes, sensor->resolution());
	if (!sensorFormat_.code)
		return Invalid;

	/* Photos have the sensor's size, everything else goes through the scaler. */
	auto isRaw = [](const StreamConfiguration &cfg) {
		return PixelFormatInfo::info(cfg.pixelFormat).colourEncoding ==
		       PixelFormatInfo::ColourEncodingRAW;
	};
	auto isPhoto = [&](const StreamConfiguration &cfg) {
		return !isRaw(cfg) && cfg.size == sensorFormat_.size;
	};

	/*
	 * One preview, and one raw or photo stream. These two share the raw unit's
	 * output.
	 */
	bool haveFull = false;
	bool haveYuv = false;
	for (auto it = config_.begin(); it != config_.end();) {
		bool &have = isRaw(*it) || isPhoto(*it) ? haveFull : haveYuv;
		if (have) {
			it = config_.erase(it);
			status = Adjusted;
			continue;
		}

		have = true;
		++it;
	}

	for (StreamConfiguration &cfg : config_) {
		const StreamConfiguration original = cfg;

		if (isRaw(cfg)) {
			cfg.pixelFormat = kRawFormats.at(sensorFormat_.code).pixelFormat;
			cfg.size = sensorFormat_.size;
			cfg.colorSpace = ColorSpace::Raw;
			cfg.setStream(&data_->rawStream_);
		} else if (isPhoto(cfg)) {
			cfg.pixelFormat = formats::NV12;
			cfg.colorSpace = ColorSpace::Sycc;
			cfg.setStream(&data_->photoStream_);
		} else {
			cfg.pixelFormat = formats::NV12;
			cfg.size.boundTo(kYuvMaxSize);
			cfg.size.expandTo(kYuvMinSize);
			cfg.size.alignDownTo(kYuvAlignWidth, kYuvAlignHeight);
			cfg.colorSpace = ColorSpace::Sycc;
			cfg.setStream(&data_->yuvStream_);
		}

		const PixelFormatInfo &format = PixelFormatInfo::info(cfg.pixelFormat);
		cfg.stride = format.stride(cfg.size.width, 0, kStrideAlign);
		cfg.frameSize = format.frameSize(cfg.size, kStrideAlign);
		cfg.bufferCount = kBufferCount;

		if (cfg.pixelFormat != original.pixelFormat || cfg.size != original.size ||
		    (original.colorSpace && cfg.colorSpace != original.colorSpace)) {
			LOG(MT6833, Debug)
				<< "Configuration adjusted from " << original.toString()
				<< " to " << cfg.toString();
			status = Adjusted;
		}
	}

	return status;
}

std::unique_ptr<CameraConfiguration>
PipelineHandlerMT6833::generateConfiguration(Camera *camera, std::span<const StreamRole> roles)
{
	MT6833CameraData *data = cameraData(camera);
	auto config = std::make_unique<MT6833CameraConfiguration>(data);

	if (roles.empty())
		return config;

	std::vector<unsigned int> codes = utils::map_keys(kRawFormats);
	V4L2SubdeviceFormat format =
		data->sensor_->getFormat(codes, data->sensor_->resolution());

	for (const StreamRole role : roles) {
		std::map<PixelFormat, std::vector<SizeRange>> formats;
		Size size;
		PixelFormat pixelFormat;

		if (role == StreamRole::Raw) {
			pixelFormat = kRawFormats.at(format.code).pixelFormat;
			size = format.size;
			formats[pixelFormat] = { SizeRange(size) };
		} else {
			pixelFormat = formats::NV12;
			size = kYuvDefaultSize;
			formats[pixelFormat] = { SizeRange(kYuvMinSize, kYuvMaxSize,
							   kYuvAlignWidth, kYuvAlignHeight) };
			if (role == StreamRole::StillCapture) {
				size = format.size;
				formats[pixelFormat].push_back(SizeRange(size));
			}
		}

		StreamConfiguration cfg{ StreamFormats{ formats } };
		cfg.pixelFormat = pixelFormat;
		cfg.size = size;
		cfg.bufferCount = kBufferCount;
		config->addConfiguration(cfg);
	}

	if (config->validate() == CameraConfiguration::Invalid)
		return {};

	return config;
}

/* The receiver takes one sensor at a time. */
int PipelineHandlerMT6833::selectSensor(const MT6833CameraData *data)
{
	for (bool enable : { false, true }) {
		for (MediaPad *pad : seninf_->entity()->pads()) {
			if (!(pad->flags() & MEDIA_PAD_FL_SINK) || pad->links().empty() ||
			    (pad->index() == data->seninfPad_) != enable)
				continue;

			int ret = pad->links()[0]->setEnabled(enable);
			if (ret)
				return ret;
		}
	}

	return 0;
}

int PipelineHandlerMT6833::setLinks(bool full, bool scaled, bool toneMap)
{
	const std::array<std::tuple<std::string, unsigned int, bool>, 4> outputs{ {
		{ "mtk-raw raw", kRawPadFull, full },
		{ "mtk-raw scaled", kRawPadScaled, scaled },
		{ "mtk-raw stats", kRawPadStats, true },
		{ "mtk-raw tone map", kRawPadToneMap, toneMap },
	} };

	for (const auto &[name, pad, enable] : outputs) {
		MediaLink *link = rawMedia_->link("mtk-raw", pad, name, 0);
		if (!link)
			return -ENODEV;

		int ret = link->setEnabled(enable);
		if (ret)
			return ret;
	}

	MediaLink *link = rawMedia_->link("mtk-raw params", 0, "mtk-raw",
					 kRawPadParams);
	if (!link)
		return -ENODEV;

	return link->setEnabled(true);
}

int PipelineHandlerMT6833::configureScaled(const V4L2SubdeviceFormat &sensorFormat,
					   const StreamConfiguration &cfg)
{
	/* Use as much of the picture as the output's shape allows. */
	Rectangle crop = sensorFormat.size.boundedToAspectRatio(cfg.size)
				 .alignedDownTo(kCropAlignWidth, kCropAlignHeight)
				 .centeredTo(Rectangle(sensorFormat.size).center());
	int ret = raw_->setSelection(kRawPadSink, V4L2_SEL_TGT_CROP, &crop);
	if (ret)
		return ret;

	V4L2SubdeviceFormat format = sensorFormat;
	format.size = cfg.size;
	ret = raw_->setFormat(kRawPadScaled, &format);
	if (ret)
		return ret;

	V4L2DeviceFormat deviceFormat{};
	deviceFormat.fourcc = V4L2PixelFormat(kRawFormats.at(sensorFormat.code).scaledFourcc);
	deviceFormat.size = cfg.size;
	ret = scaled_->setFormat(&deviceFormat);
	if (ret)
		return ret;

	ret = dipInput_->setFormat(&deviceFormat);
	if (ret)
		return ret;

	V4L2DeviceFormat yuvFormat{};
	yuvFormat.fourcc = dipOutput_->toV4L2PixelFormat(cfg.pixelFormat);
	yuvFormat.size = cfg.size;
	yuvFormat.planesCount = 1;
	yuvFormat.planes[0].bpl = cfg.stride;
	ret = dipOutput_->setFormat(&yuvFormat);
	if (ret)
		return ret;

	V4L2DeviceFormat previousFormat = yuvFormat;
	ret = dipPrevious_->setFormat(&previousFormat);
	if (ret)
		return ret;

	if (format.size != cfg.size || deviceFormat.size != cfg.size ||
	    yuvFormat.size != cfg.size || yuvFormat.planes[0].bpl != cfg.stride ||
	    previousFormat.size != cfg.size ||
	    previousFormat.planes[0].bpl != cfg.stride) {
		LOG(MT6833, Error) << "Unable to configure " << cfg.toString();
		return -EINVAL;
	}

	return 0;
}

int PipelineHandlerMT6833::configureFull(const V4L2SubdeviceFormat &sensorFormat)
{
	const PixelFormat &pixelFormat = kRawFormats.at(sensorFormat.code).pixelFormat;
	V4L2DeviceFormat format{};

	format.fourcc = full_->toV4L2PixelFormat(pixelFormat);
	format.size = sensorFormat.size;

	return full_->setFormat(&format);
}

int PipelineHandlerMT6833::configurePhoto(const V4L2SubdeviceFormat &sensorFormat,
					  const StreamConfiguration &cfg)
{
	V4L2DeviceFormat rawFormat{};
	rawFormat.fourcc = V4L2PixelFormat(kRawFormats.at(sensorFormat.code).fullFourcc);
	rawFormat.size = sensorFormat.size;
	int ret = full_->setFormat(&rawFormat);
	if (ret)
		return ret;

	ret = photoInput_->setFormat(&rawFormat);
	if (ret)
		return ret;

	V4L2DeviceFormat yuvFormat{};
	yuvFormat.fourcc = photoOutput_->toV4L2PixelFormat(cfg.pixelFormat);
	yuvFormat.size = cfg.size;
	yuvFormat.planesCount = 1;
	yuvFormat.planes[0].bpl = cfg.stride;
	ret = photoOutput_->setFormat(&yuvFormat);
	if (ret)
		return ret;

	if (rawFormat.size != cfg.size || yuvFormat.size != cfg.size ||
	    yuvFormat.planes[0].bpl != cfg.stride) {
		LOG(MT6833, Error) << "Unable to configure " << cfg.toString();
		return -EINVAL;
	}

	return 0;
}

int PipelineHandlerMT6833::configure(Camera *camera, CameraConfiguration *c)
{
	MT6833CameraConfiguration *config = static_cast<MT6833CameraConfiguration *>(c);
	MT6833CameraData *data = cameraData(camera);
	const StreamConfiguration *yuvConfig = nullptr;
	const StreamConfiguration *photoConfig = nullptr;

	data->rawActive_ = false;
	for (const StreamConfiguration &cfg : *config) {
		if (cfg.stream() == &data->yuvStream_)
			yuvConfig = &cfg;
		else if (cfg.stream() == &data->photoStream_)
			photoConfig = &cfg;
		else
			data->rawActive_ = true;
	}
	data->yuvActive_ = yuvConfig;
	data->photoActive_ = photoConfig;

	int ret = selectSensor(data);
	if (ret)
		return ret;
	ret = setLinks(data->rawActive_ || data->photoActive_, data->yuvActive_,
		       data->toneMapActive());
	if (ret)
		return ret;

	V4L2SubdeviceFormat sensorFormat = config->sensorFormat();
	ret = data->sensor_->setFormat(&sensorFormat, config->combinedTransform());
	if (ret)
		return ret;

	V4L2SubdeviceFormat format = sensorFormat;
	ret = seninf_->setFormat(data->seninfPad_, &format);
	if (ret)
		return ret;
	ret = raw_->setFormat(kRawPadSink, &format);
	if (ret)
		return ret;

	if (data->rawActive_) {
		ret = configureFull(sensorFormat);
		if (ret)
			return ret;
	}

	if (photoConfig) {
		ret = configurePhoto(sensorFormat, *photoConfig);
		if (ret)
			return ret;
	}

	if (yuvConfig) {
		ret = configureScaled(sensorFormat, *yuvConfig);
		if (ret)
			return ret;
	}

	ipa::mt6833::IPAConfigInfo configInfo{};
	ret = data->sensor_->sensorInfo(&configInfo.sensorInfo);
	if (ret)
		return ret;
	configInfo.sensorControls = data->sensor_->controls();
	if (yuvConfig) {
		ret = raw_->getSelection(kRawPadSink, V4L2_SEL_TGT_CROP, &configInfo.crop);
		if (ret)
			return ret;
		configInfo.outputSize = yuvConfig->size;
	}

	ControlList sensorControls;
	ret = data->ipa_->configure(configInfo, &data->ipaControls_, &sensorControls);
	if (ret) {
		LOG(MT6833, Error) << "Failed to configure the IPA";
		return ret;
	}

	ret = data->sensor_->setControls(&sensorControls);
	if (ret)
		return ret;

	data->updateControls();

	return 0;
}

/* -----------------------------------------------------------------------------
 * Streaming
 */

int PipelineHandlerMT6833::exportFrameBuffers(Camera *camera, Stream *stream,
					      std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	MT6833CameraData *data = cameraData(camera);
	unsigned int count = stream->configuration().bufferCount;

	if (stream == &data->yuvStream_)
		return dipOutput_->exportBuffers(count, buffers);
	if (stream == &data->photoStream_)
		return photoOutput_->exportBuffers(count, buffers);

	return full_->exportBuffers(count, buffers);
}

int PipelineHandlerMT6833::allocateBuffers(MT6833CameraData *data)
{
	unsigned int cookie = 1;

	auto allocate = [&](V4L2VideoDevice *device, Buffers &buffers,
			    std::queue<FrameBuffer *> &free, bool ipa) {
		int ret = device->allocateBuffers(kBufferCount, &buffers);
		if (ret < 0)
			return ret;

		for (const auto &buffer : buffers) {
			free.push(buffer.get());
			if (!ipa)
				continue;

			std::span<const FrameBuffer::Plane> planes = buffer->planes();
			buffer->setCookie(cookie++);
			ipaBuffers_.emplace_back(buffer->cookie(),
						 std::vector<FrameBuffer::Plane>{ planes.begin(),
										  planes.end() });
		}

		return 0;
	};

	int ret = allocate(rawParams_.get(), rawParamsBuffers_, freeRawParams_, true);
	if (ret)
		return ret;
	ret = allocate(dipParams_.get(), dipParamsBuffers_, freeDipParams_, true);
	if (ret)
		return ret;
	if (data->photoActive_) {
		ret = allocate(photoParams_.get(), photoParamsBuffers_, freePhotoParams_, true);
		if (ret)
			return ret;
	}
	data->ipa_->mapBuffers(ipaBuffers_, false);

	std::size_t numParams = ipaBuffers_.size();
	ret = allocate(stats_.get(), statsBuffers_, freeStats_, true);
	if (ret)
		return ret;
	if (data->toneMapActive()) {
		ret = allocate(toneMap_.get(), toneMapBuffers_, freeToneMap_, true);
		if (ret)
			return ret;
	}
	if (data->yuvActive_) {
		ret = allocate(dipStats_.get(), dipStatsBuffers_, freeDipStats_, true);
		if (ret)
			return ret;
	}
	data->ipa_->mapBuffers({ ipaBuffers_.begin() + numParams, ipaBuffers_.end() }, true);

	if (phase_) {
		std::size_t numBuffers = ipaBuffers_.size();
		std::queue<FrameBuffer *> unused;
		ret = allocate(phase_.get(), phaseBuffers_, unused, true);
		if (ret)
			return ret;
		data->ipa_->mapBuffers({ ipaBuffers_.begin() + numBuffers, ipaBuffers_.end() },
				       true);
	}

	if (data->rawActive_) {
		ret = full_->importBuffers(data->rawStream_.configuration().bufferCount);
		if (ret)
			return ret;
	}

	if (data->photoActive_) {
		ret = allocate(full_.get(), fullBuffers_, freeFull_, false);
		if (ret)
			return ret;
		ret = photoInput_->importBuffers(kBufferCount);
		if (ret)
			return ret;
		ret = photoToneMap_->importBuffers(kBufferCount);
		if (ret)
			return ret;
		ret = photoOutput_->importBuffers(data->photoStream_.configuration().bufferCount);
		if (ret)
			return ret;
	}

	if (!data->yuvActive_)
		return 0;

	ret = allocate(scaled_.get(), scaledBuffers_, freeScaled_, false);
	if (ret)
		return ret;
	ret = dipInput_->importBuffers(kBufferCount);
	if (ret)
		return ret;
	ret = dipToneMap_->importBuffers(kBufferCount);
	if (ret)
		return ret;

	unsigned int count = data->yuvStream_.configuration().bufferCount;
	ret = dipPrevious_->importBuffers(count);
	if (ret)
		return ret;

	return dipOutput_->importBuffers(count);
}

void PipelineHandlerMT6833::freeBuffers(MT6833CameraData *data)
{
	std::vector<unsigned int> ids;
	for (const IPABuffer &buffer : ipaBuffers_)
		ids.push_back(buffer.id);
	data->ipa_->unmapBuffers(ids);
	ipaBuffers_.clear();

	freeScaled_ = {};
	freeStats_ = {};
	freeToneMap_ = {};
	freeDipStats_ = {};
	freeRawParams_ = {};
	freeDipParams_ = {};
	freeFull_ = {};
	freePhotoParams_ = {};

	scaledBuffers_.clear();
	statsBuffers_.clear();
	toneMapBuffers_.clear();
	dipStatsBuffers_.clear();
	rawParamsBuffers_.clear();
	dipParamsBuffers_.clear();
	fullBuffers_.clear();
	photoParamsBuffers_.clear();
	phaseBuffers_.clear();

	if (phase_)
		phase_->releaseBuffers();
	for (V4L2VideoDevice *device : { full_.get(), scaled_.get(), stats_.get(),
					 toneMap_.get(), rawParams_.get(), dipInput_.get(),
					 dipOutput_.get(), dipParams_.get(),
					 dipPrevious_.get(), dipToneMap_.get(),
					 dipStats_.get(), photoInput_.get(),
					 photoOutput_.get(), photoParams_.get(),
					 photoToneMap_.get() })
		device->releaseBuffers();
}

/* Joins the raw unit's stream, so that has to run already. */
void PipelineHandlerMT6833::startPhase()
{
	/* Not every sensor has these pixels, and all else works without. */
	if (!phase_ || phase_->streamOn())
		return;

	for (const auto &buffer : phaseBuffers_)
		phase_->queueBuffer(buffer.get());
}

int PipelineHandlerMT6833::startDevices(MT6833CameraData *data)
{
	std::vector<V4L2VideoDevice *> devices;

	if (data->yuvActive_)
		devices = { dipParams_.get(), dipPrevious_.get(), dipToneMap_.get(),
			    dipStats_.get(), dipOutput_.get(),
			    dipInput_.get(), scaled_.get() };
	if (data->photoActive_)
		devices.insert(devices.end(), { photoParams_.get(), photoToneMap_.get(),
						photoOutput_.get(), photoInput_.get() });
	if (data->rawActive_ || data->photoActive_)
		devices.push_back(full_.get());
	if (data->toneMapActive())
		devices.push_back(toneMap_.get());
	devices.insert(devices.end(), { rawParams_.get(), stats_.get() });

	for (V4L2VideoDevice *device : devices) {
		int ret = device->streamOn();
		if (ret)
			return ret;
	}

	return 0;
}

void PipelineHandlerMT6833::stopDevices()
{
	if (phase_)
		phase_->streamOff();
	for (V4L2VideoDevice *device : { stats_.get(), toneMap_.get(), rawParams_.get(), full_.get(),
					 scaled_.get(), dipInput_.get(), dipOutput_.get(),
					 dipPrevious_.get(), dipToneMap_.get(),
					 dipStats_.get(), dipParams_.get(),
					 photoInput_.get(), photoOutput_.get(),
					 photoToneMap_.get(), photoParams_.get() })
		device->streamOff();
}

/* The devices serve one camera at a time. */
void PipelineHandlerMT6833::connectSignals(MT6833CameraData *data)
{
	raw_->frameStart.connect(data, &MT6833CameraData::frameStart);
	full_->bufferReady.connect(data, &MT6833CameraData::fullReady);
	scaled_->bufferReady.connect(data, &MT6833CameraData::scaledReady);
	stats_->bufferReady.connect(data, &MT6833CameraData::statsReady);
	toneMap_->bufferReady.connect(data, &MT6833CameraData::toneMapReady);
	if (phase_)
		phase_->bufferReady.connect(data, &MT6833CameraData::phaseReady);
	rawParams_->bufferReady.connect(data, &MT6833CameraData::rawParamsReady);
	dipInput_->bufferReady.connect(data, &MT6833CameraData::dipInputReady);
	dipOutput_->bufferReady.connect(data, &MT6833CameraData::dipOutputReady);
	dipParams_->bufferReady.connect(data, &MT6833CameraData::dipParamsReady);
	dipPrevious_->bufferReady.connect(data, &MT6833CameraData::dipPreviousReady);
	dipToneMap_->bufferReady.connect(data, &MT6833CameraData::dipToneMapReady);
	dipStats_->bufferReady.connect(data, &MT6833CameraData::dipStatsReady);
	photoToneMap_->bufferReady.connect(data, &MT6833CameraData::photoToneMapReady);
	photoInput_->bufferReady.connect(data, &MT6833CameraData::photoInputReady);
	photoOutput_->bufferReady.connect(data, &MT6833CameraData::dipOutputReady);
	photoParams_->bufferReady.connect(data, &MT6833CameraData::photoParamsReady);
}

void PipelineHandlerMT6833::disconnectSignals(MT6833CameraData *data)
{
	raw_->frameStart.disconnect(data);
	if (phase_)
		phase_->bufferReady.disconnect(data);
	for (V4L2VideoDevice *device : { full_.get(), scaled_.get(), stats_.get(),
					 toneMap_.get(), rawParams_.get(), dipInput_.get(),
					 dipOutput_.get(), dipParams_.get(),
					 dipPrevious_.get(), dipToneMap_.get(),
					 dipStats_.get(), photoInput_.get(),
					 photoOutput_.get(), photoParams_.get(),
					 photoToneMap_.get() })
		device->bufferReady.disconnect(data);
}

int PipelineHandlerMT6833::start(Camera *camera, [[maybe_unused]] const ControlList *controls)
{
	MT6833CameraData *data = cameraData(camera);

	int ret = allocateBuffers(data);
	if (ret)
		goto error;

	connectSignals(data);
	data->delayedCtrls_->reset();
	data->lastOutput_.clear();
	data->running_ = true;
	data->phaseStarted_ = false;
	data->startLens();

	ret = data->ipa_->start();
	if (ret)
		goto error;

	ret = raw_->setFrameStartEnabled(true);
	if (ret)
		goto error_stop;

	ret = startDevices(data);
	if (ret)
		goto error_stop;

	return 0;

error_stop:
	stopDevices();
	raw_->setFrameStartEnabled(false);
	data->ipa_->stop();
	data->parkLens();
error:
	disconnectSignals(data);
	data->running_ = false;
	freeBuffers(data);
	LOG(MT6833, Error) << "Failed to start camera " << camera->id();

	return ret;
}

void PipelineHandlerMT6833::stopDevice(Camera *camera)
{
	MT6833CameraData *data = cameraData(camera);

	data->running_ = false;
	stopDevices();
	raw_->setFrameStartEnabled(false);
	data->ipa_->stop();

	data->parkLens();

	disconnectSignals(data);
	data->cancelRequests();
	data->lastOutput_.clear();
	freeBuffers(data);
}

int PipelineHandlerMT6833::queueRequestDevice(Camera *camera, Request *request)
{
	MT6833CameraData *data = cameraData(camera);

	const auto &pattern = request->controls().get(controls::draft::TestPatternMode);
	if (pattern) {
		int ret = data->sensor_->setTestPatternMode(
			static_cast<controls::draft::TestPatternModeEnum>(*pattern));
		if (ret)
			LOG(MT6833, Error) << "Failed to set the test pattern mode";
	}

	data->pendingRequests_.push(request);
	data->queuePendingRequests();

	return 0;
}

/* -----------------------------------------------------------------------------
 * Match and setup
 */

int PipelineHandlerMT6833::createCamera(MediaPad *sink)
{
	auto data = std::make_unique<MT6833CameraData>(this);
	int ret = data->init(sink);
	if (ret)
		return ret;

	MT6833CameraData *d = data.get();
	std::set<Stream *> streams{ &d->yuvStream_, &d->rawStream_, &d->photoStream_ };
	const std::string &id = d->sensor_->id();
	registerCamera(Camera::create(std::move(data), id, streams));

	return 0;
}

bool PipelineHandlerMT6833::match(DeviceEnumerator *enumerator)
{
	DeviceMatch rawMatch("mtk-raw");
	rawMatch.add("mtk-seninf");
	rawMatch.add("mtk-raw");
	rawMatch.add("mtk-raw raw");
	rawMatch.add("mtk-raw scaled");
	rawMatch.add("mtk-raw stats");
	rawMatch.add("mtk-raw tone map");
	rawMatch.add("mtk-raw params");

	DeviceMatch dipMatch("mtk-dip");
	dipMatch.add("mtk-dip input");
	dipMatch.add("mtk-dip output");
	dipMatch.add("mtk-dip params");
	dipMatch.add("mtk-dip previous");
	dipMatch.add("mtk-dip tone map");
	dipMatch.add("mtk-dip stats");
	dipMatch.add("mtk-dip photo input");
	dipMatch.add("mtk-dip photo output");
	dipMatch.add("mtk-dip photo params");
	dipMatch.add("mtk-dip photo tone map");

	rawMedia_ = acquireMediaDevice(enumerator, rawMatch);
	if (!rawMedia_)
		return false;

	dipMedia_ = acquireMediaDevice(enumerator, dipMatch);
	if (!dipMedia_)
		return false;

	seninf_ = V4L2Subdevice::fromEntityName(rawMedia_.get(), "mtk-seninf");
	raw_ = V4L2Subdevice::fromEntityName(rawMedia_.get(), "mtk-raw");
	for (V4L2Subdevice *device : { seninf_.get(), raw_.get() }) {
		if (!device || device->open())
			return false;
	}

	full_ = V4L2VideoDevice::fromEntityName(rawMedia_.get(), "mtk-raw raw");
	scaled_ = V4L2VideoDevice::fromEntityName(rawMedia_.get(), "mtk-raw scaled");
	stats_ = V4L2VideoDevice::fromEntityName(rawMedia_.get(), "mtk-raw stats");
	rawParams_ = V4L2VideoDevice::fromEntityName(rawMedia_.get(), "mtk-raw params");
	toneMap_ = V4L2VideoDevice::fromEntityName(rawMedia_.get(), "mtk-raw tone map");
	dipToneMap_ = V4L2VideoDevice::fromEntityName(dipMedia_.get(), "mtk-dip tone map");
	dipStats_ = V4L2VideoDevice::fromEntityName(dipMedia_.get(), "mtk-dip stats");
	photoToneMap_ = V4L2VideoDevice::fromEntityName(dipMedia_.get(), "mtk-dip photo tone map");
	dipInput_ = V4L2VideoDevice::fromEntityName(dipMedia_.get(), "mtk-dip input");
	dipOutput_ = V4L2VideoDevice::fromEntityName(dipMedia_.get(), "mtk-dip output");
	dipParams_ = V4L2VideoDevice::fromEntityName(dipMedia_.get(), "mtk-dip params");
	dipPrevious_ = V4L2VideoDevice::fromEntityName(dipMedia_.get(), "mtk-dip previous");
	photoInput_ = V4L2VideoDevice::fromEntityName(dipMedia_.get(), "mtk-dip photo input");
	photoOutput_ = V4L2VideoDevice::fromEntityName(dipMedia_.get(), "mtk-dip photo output");
	photoParams_ = V4L2VideoDevice::fromEntityName(dipMedia_.get(), "mtk-dip photo params");
	for (V4L2VideoDevice *device : { full_.get(), scaled_.get(), stats_.get(),
					 toneMap_.get(), rawParams_.get(), dipInput_.get(),
					 dipOutput_.get(), dipParams_.get(),
					 dipPrevious_.get(), dipToneMap_.get(),
					 dipStats_.get(), photoInput_.get(),
					 photoOutput_.get(), photoParams_.get(),
					 photoToneMap_.get() }) {
		if (!device || device->open())
			return false;
	}

	phase_ = V4L2VideoDevice::fromEntityName(rawMedia_.get(), "mtk-camsv capture");
	if (phase_ && phase_->open())
		phase_.reset();

	unsigned int cameras = 0;
	for (MediaPad *pad : seninf_->entity()->pads()) {
		if (!(pad->flags() & MEDIA_PAD_FL_SINK) || pad->links().empty())
			continue;
		if (!createCamera(pad))
			cameras++;
	}

	return cameras > 0;
}

REGISTER_PIPELINE_HANDLER(PipelineHandlerMT6833, "mt6833")

} /* namespace libcamera */
