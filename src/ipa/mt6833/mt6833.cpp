/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2019-2020, Google Inc.
 *
 * MediaTek MT6833 image processing algorithms
 */

#include <errno.h>
#include <map>
#include <optional>
#include <string.h>
#include <vector>

#include <linux/media/mediatek/mt6833-isp.h>
#include <linux/v4l2-controls.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/ipa_module_info.h>
#include <libcamera/ipa/mt6833_ipa_interface.h>

#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/yaml_parser.h"

#include "algorithms/algorithm.h"

#include "ipa_context.h"
#include "module.h"
#include "phase.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPAMT6833)

namespace ipa::mt6833 {

/* Maximum number of frame contexts to be held */
static constexpr uint32_t kMaxFrameContexts = 16;

/* Wider pictures get halved before the statistics */
static constexpr unsigned int kMaxWholeWidth = 3280;

class IPAMT6833 : public IPAMT6833Interface, public Module
{
public:
	IPAMT6833();

	int init(const IPASettings &settings, const IPAConfigInfo &configInfo,
		 const std::vector<uint8_t> &moduleData, ControlInfoMap *ipaControls) override;
	int start() override;
	void stop() override;
	int configure(const IPAConfigInfo &configInfo, ControlInfoMap *ipaControls,
		      ControlList *sensorControls) override;
	void mapBuffers(const std::vector<IPABuffer> &buffers, bool readOnly) override;
	void unmapBuffers(const std::vector<unsigned int> &ids) override;
	void queueRequest(const uint32_t frame, const ControlList &controls) override;
	void computeParams(const uint32_t frame, const uint32_t rawBufferId,
			   const uint32_t dipBufferId, const uint32_t photoBufferId,
			   const bool havePrevious) override;
	void processPhase(const uint32_t bufferId) override;
	void processDipStats(const uint32_t bufferId, const uint32_t bytesUsed) override;
	void processStats(const uint32_t frame, const uint32_t bufferId,
			  const uint32_t toneMapBufferId,
			  const ControlList &sensorControls) override;

protected:
	std::string logPrefix() const override;

private:
	ControlList exposureControls(uint32_t exposure, double gain) const;

	std::map<unsigned int, MappedFrameBuffer> buffers_;

	struct IPAContext context_;

	/* Where the lens was last sent */
	std::optional<uint32_t> lensPosition_;
};

IPAMT6833::IPAMT6833()
	: context_(kMaxFrameContexts)
{
}

std::string IPAMT6833::logPrefix() const
{
	return "mt6833";
}

int IPAMT6833::init(const IPASettings &settings, const IPAConfigInfo &configInfo,
		    const std::vector<uint8_t> &moduleData, ControlInfoMap *ipaControls)
{
	context_.sensorInfo = configInfo.sensorInfo;
	context_.sensorControls = configInfo.sensorControls;

	context_.camHelper = CameraSensorHelperFactoryBase::create(settings.sensorModel);
	if (!context_.camHelper) {
		LOG(IPAMT6833, Error)
			<< "Failed to create camera sensor helper for "
			<< settings.sensorModel;
		return -ENODEV;
	}

	context_.module.parse(settings.sensorModel, moduleData);

	File file(settings.configurationFile);
	if (!file.open(File::OpenModeFlag::ReadOnly)) {
		int ret = file.error();
		LOG(IPAMT6833, Error)
			<< "Failed to open configuration file "
			<< settings.configurationFile << ": " << strerror(-ret);
		return ret;
	}

	std::unique_ptr<ValueNode> data = YamlParser::parse(file);
	if (!data)
		return -EINVAL;

	if (!data->contains("algorithms")) {
		LOG(IPAMT6833, Error)
			<< "Tuning file doesn't contain any algorithm";
		return -EINVAL;
	}

	int ret = createAlgorithms(context_, (*data)["algorithms"]);
	if (ret)
		return ret;

	*ipaControls = ControlInfoMap(ControlInfoMap::Map(context_.ctrlMap),
				      controls::controls);

	return 0;
}

int IPAMT6833::start()
{
	lensPosition_ = context_.activeState.af.position;
	if (lensPosition_)
		setLensPosition.emit(*lensPosition_);

	return 0;
}

void IPAMT6833::stop()
{
	context_.frameContexts.clear();
}

int IPAMT6833::configure(const IPAConfigInfo &configInfo, ControlInfoMap *ipaControls,
			 ControlList *sensorControls)
{
	context_.sensorInfo = configInfo.sensorInfo;
	context_.sensorControls = configInfo.sensorControls;

	/* Clear the IPA context before the streaming session. */
	context_.configuration = {};
	context_.activeState = {};
	context_.frameContexts.clear();

	Size size = context_.sensorInfo.outputSize;
	if (size.width > kMaxWholeWidth)
		size = size / 2;
	Size window = Size(size.width / MT6833_RAW_WINDOWS_H,
			   size.height / MT6833_RAW_WINDOWS_V)
			      .alignedDownTo(4, 2);
	context_.configuration.windowPixels = window.width * window.height / 4;
	context_.configuration.crop = configInfo.crop;
	context_.configuration.outputSize = configInfo.outputSize;

	for (const auto &algo : algorithms()) {
		int ret = algo->configure(context_, context_.sensorInfo);
		if (ret)
			return ret;
	}

	const auto &automatic = context_.activeState.agc.automatic;
	*sensorControls = exposureControls(automatic.exposure, automatic.gain);

	*ipaControls = ControlInfoMap(ControlInfoMap::Map(context_.ctrlMap),
				      controls::controls);

	return 0;
}

void IPAMT6833::mapBuffers(const std::vector<IPABuffer> &buffers, bool readOnly)
{
	for (const IPABuffer &buffer : buffers) {
		const FrameBuffer fb(buffer.planes);
		buffers_.emplace(buffer.id,
				 MappedFrameBuffer(&fb,
						   readOnly ? MappedFrameBuffer::MapFlag::Read
							    : MappedFrameBuffer::MapFlag::ReadWrite));
	}
}

void IPAMT6833::unmapBuffers(const std::vector<unsigned int> &ids)
{
	for (unsigned int id : ids)
		buffers_.erase(id);
}

void IPAMT6833::queueRequest(const uint32_t frame, const ControlList &controls)
{
	IPAFrameContext &frameContext = context_.frameContexts.alloc(frame);

	for (const auto &algo : algorithms())
		algo->queueRequest(context_, frame, frameContext, controls);
}

void IPAMT6833::computeParams(const uint32_t frame, const uint32_t rawBufferId,
			      const uint32_t dipBufferId, const uint32_t photoBufferId,
			      const bool havePrevious)
{
	IPAFrameContext &frameContext = context_.frameContexts.get(frame);
	frameContext.dip.havePrevious = havePrevious;
	frameContext.dip.usesPrevious = false;
	frameContext.dip.usesToneMap = false;

	Params params(buffers_.at(rawBufferId).planes()[0],
		      buffers_.at(dipBufferId).planes()[0]);
	if (photoBufferId)
		params.photo.emplace(buffers_.at(photoBufferId).planes()[0],
				     V4L2_ISP_PARAMS_VERSION_V1);

	for (const auto &algo : algorithms())
		algo->prepare(context_, frame, frameContext, &params);

	paramsComputed.emit(frame, params.raw.bytesused(), params.dip.bytesused(),
			    params.photo ? params.photo->bytesused() : 0,
			    frameContext.dip.usesPrevious, frameContext.dip.usesToneMap);
}

void IPAMT6833::processPhase(const uint32_t bufferId)
{
	PhaseRegions regions;

	if (measurePhase(buffers_.at(bufferId).planes()[0], regions))
		context_.activeState.af.phase = regions;

	phaseProcessed.emit(bufferId);
}

void IPAMT6833::processDipStats(const uint32_t bufferId, const uint32_t bytesUsed)
{
	const mt6833_dip_stats *stats =
		reinterpret_cast<const mt6833_dip_stats *>(buffers_.at(bufferId).planes()[0].data());

	context_.activeState.dipStats.assign(stats, stats + bytesUsed / sizeof(*stats));
}

void IPAMT6833::processStats(const uint32_t frame, const uint32_t bufferId,
			     const uint32_t toneMapBufferId,
			     const ControlList &sensorControls)
{
	IPAFrameContext &frameContext = context_.frameContexts.get(frame);
	const mt6833_raw_stats *stats =
		reinterpret_cast<const mt6833_raw_stats *>(buffers_.at(bufferId).planes()[0].data());

	frameContext.toneMap = nullptr;
	if (toneMapBufferId)
		frameContext.toneMap = reinterpret_cast<const mt6833_tone_map *>(
			buffers_.at(toneMapBufferId).planes()[0].data());

	std::tie(frameContext.sensor.exposure, frameContext.sensor.gain) =
		agc::extractControls(sensorControls, context_.camHelper.get());

	ControlList metadata(controls::controls);

	for (const auto &algo : algorithms())
		algo->process(context_, frame, frameContext, stats, metadata);
	frameContext.toneMap = nullptr;

	/* The frame context's automatic values are older than the pipeline is deep. */
	const agc::FrameContext &agc = frameContext.agc;
	const auto &automatic = context_.activeState.agc.automatic;

	setSensorControls.emit(exposureControls(
		agc.autoExposureEnabled ? automatic.exposure : agc.exposure,
		agc.autoGainEnabled ? automatic.gain : agc.gain));

	const std::optional<uint32_t> &position = context_.activeState.af.position;
	if (position && position != lensPosition_) {
		lensPosition_ = position;
		setLensPosition.emit(*position);
	}

	metadataReady.emit(frame, metadata);
}

ControlList IPAMT6833::exposureControls(uint32_t exposure, double gain) const
{
	ControlList ctrls(context_.sensorControls);
	agc::prepareControls(ctrls, context_.camHelper.get(), exposure, gain);

	return ctrls;
}

} /* namespace ipa::mt6833 */

/*
 * External IPA module interface
 */

extern "C" {
const struct IPAModuleInfo ipaModuleInfo = {
	IPA_MODULE_API_VERSION,
	1,
	"mt6833",
};

IPAInterface *ipaCreate()
{
	return new ipa::mt6833::IPAMT6833();
}
}

} /* namespace libcamera */
