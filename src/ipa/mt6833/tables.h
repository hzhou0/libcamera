/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * MediaTek MT6833 tuning values at a few points, blended in between
 */

#pragma once

#include <algorithm>
#include <functional>
#include <vector>

#include "libcamera/internal/value_node.h"

namespace libcamera {

namespace ipa::mt6833 {

inline double ramp(double x, double start, double end)
{
	return std::clamp((x - start) / (end - start), 0.0, 1.0);
}

/* Blend \a eval(index) between the two nodes around \a x */
template<typename Nodes, typename Eval>
inline double interpolate(const Nodes &nodes, double x, Eval eval)
{
	auto next = std::upper_bound(nodes.begin(), nodes.end(), x);
	if (next == nodes.begin())
		return eval(0);
	if (next == nodes.end())
		return eval(nodes.size() - 1);

	unsigned int i = next - nodes.begin();
	double t = (x - nodes[i - 1]) / (nodes[i] - nodes[i - 1]);

	return eval(i - 1) * (1 - t) + eval(i) * t;
}

inline double evalCurve(const std::vector<double> &nodes, const std::vector<double> &values,
			double x)
{
	return interpolate(nodes, x, [&](unsigned int i) { return values[i]; });
}

inline double evalTable(const std::vector<double> &rows, const std::vector<double> &columns,
			const std::vector<std::vector<double>> &values, double row, double column)
{
	return interpolate(rows, row, [&](unsigned int i) {
		return evalCurve(columns, values[i], column);
	});
}

inline bool parseCurve(const ValueNode &node, std::vector<double> &values, size_t size = 0)
{
	values = node.get<std::vector<double>>().value_or(std::vector<double>{});

	return !values.empty() && (!size || values.size() == size);
}

inline bool parseNodes(const ValueNode &node, std::vector<double> &values)
{
	return parseCurve(node, values) &&
	       std::is_sorted(values.begin(), values.end(), std::less_equal<>{});
}

inline bool parseTable(const ValueNode &node, std::vector<std::vector<double>> &values,
		       size_t rows, size_t columns)
{
	for (const auto &row : node.asList()) {
		if (!parseCurve(row, values.emplace_back(), columns))
			return false;
	}

	return values.size() == rows;
}

} /* namespace ipa::mt6833 */

} /* namespace libcamera */
