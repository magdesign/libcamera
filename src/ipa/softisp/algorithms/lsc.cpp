/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Lens shading correction
 */

#include "lsc.h"

#include <algorithm>
#include <array>

#include <libcamera/base/log.h>

#include "libcamera/internal/software_isp/swisp_stats.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftIspLsc)

int Lsc::init(IPAContext &context, const ValueNode &tuningData)
{
	static constexpr unsigned int kGridSize = DebayerParams::kLscGridSize;

	for (unsigned int i = 0; i < kGridSize; i++)
		gridPos_.push_back(static_cast<double>(i) / (kGridSize - 1));

	int ret = lscAlgo_.init(tuningData, context.ctrlMap,
			     { .keys = { "r", "g", "b" },
			       .numHSamples = kGridSize,
			       .numVSamples = kGridSize,
			       .sensorSize = context.sensorInfo.activeArea.size() });
	if (ret)
		return ret;

	context.lscEnabled = true;

	return 0;
}

int Lsc::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	return lscAlgo_.configure(context.activeState.lsc,
				  context.sensorInfo.analogCrop,
				  gridPos_, gridPos_);
}

void Lsc::prepare(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  DebayerParams *params)
{
	unsigned int ct = frameContext.awb.colourTemperature;
	constexpr unsigned int minTemperatureChange = 100;

	if (!frameContext.lsc.enabled) {
		context.activeState.lscGains = RGB<double>{ { 1.0, 1.0, 1.0 } };
		context.activeState.lscZoneGains.clear();
		if (lastAppliedCt_ != 0) {
			params->lscLut = DebayerParams::identityLscLut;
			params->lscLutVersion++;
			lastAppliedCt_ = 0;

			LOG(IPASoftIspLsc, Debug)
				<< "LSC disabled (version " << params->lscLutVersion << ")";
		}
		return;
	}

	context.activeState.lscGains = meanGains_;
	context.activeState.lscZoneGains = zoneGains_;

	if (utils::abs_diff(ct, lastAppliedCt_) < minTemperatureChange)
		return;

	const auto &set = lscAlgo_.interpolateComponents(ct);

	const auto &red = set.at("r");
	const auto &green = set.at("g");
	const auto &blue = set.at("b");

	DebayerParams::LscLookupTable &lut = params->lscLut;
	constexpr unsigned int gridSize = DebayerParams::kLscGridSize;
	for (unsigned int i = 0, j = 0; i < gridSize * gridSize; i++) {
		lut[j++] = red[i];
		lut[j++] = green[i];
		lut[j++] = blue[i];
		lut[j++] = 0; /* padding */
	}
	params->lscLutVersion++;

	meanGains_ = meanGains(red, green, blue);
	context.activeState.lscGains = meanGains_;
	zoneGains_ = zoneGains(red, green, blue);
	context.activeState.lscZoneGains = zoneGains_;

	LOG(IPASoftIspLsc, Debug)
		<< "LSC updated to version " << params->lscLutVersion
		<< " and temperature " << ct << " (was " << lastAppliedCt_
		<< "), mean gains " << meanGains_;

	lastAppliedCt_ = ct;
}

/*
 * The mean gain the tables apply to each colour, relative to green. A uniform
 * grey surface reaches the sensor as 1 / gain of the image centre at each
 * position, so the statistics, which are gathered before the correction, see
 * the mean of 1 / gain: the harmonic mean of the gains, with the grid points
 * weighted by the image area they cover, converts them to corrected values.
 */
template<typename T>
std::vector<RGB<double>> Lsc::zoneGains(const T &red, const T &green, const T &blue)
{
	/*
	 * Bilinear sample of the grid at the centre of each AWB zone. The
	 * grid spans the sensor area that the statistics window covers.
	 */
	constexpr unsigned int gridSize = DebayerParams::kLscGridSize;
	constexpr unsigned int zonesX = SwIspStats::kAwbZonesX;
	constexpr unsigned int zonesY = SwIspStats::kAwbZonesY;
	const std::array<const T *, 3> tables = { &red, &green, &blue };
	std::vector<RGB<double>> gains(zonesX * zonesY);

	for (unsigned int zy = 0; zy < zonesY; zy++) {
		const double gy = (zy + 0.5) / zonesY * (gridSize - 1);
		const unsigned int y0 = std::min(static_cast<unsigned int>(gy), gridSize - 2);
		const double fy = gy - y0;

		for (unsigned int zx = 0; zx < zonesX; zx++) {
			const double gx = (zx + 0.5) / zonesX * (gridSize - 1);
			const unsigned int x0 = std::min(static_cast<unsigned int>(gx), gridSize - 2);
			const double fx = gx - x0;
			RGB<double> &zone = gains[zy * zonesX + zx];

			for (unsigned int c = 0; c < 3; c++) {
				auto at = [&](unsigned int x, unsigned int y) {
					return static_cast<double>((*tables[c])[y * gridSize + x]);
				};
				zone[c] = (at(x0, y0) * (1 - fx) + at(x0 + 1, y0) * fx) * (1 - fy) +
					  (at(x0, y0 + 1) * (1 - fx) + at(x0 + 1, y0 + 1) * fx) * fy;
			}
			zone = zone / std::max(zone.g(), 1.0);
		}
	}

	return gains;
}

template<typename T>
RGB<double> Lsc::meanGains(const T &red, const T &green, const T &blue)
{
	constexpr unsigned int gridSize = DebayerParams::kLscGridSize;
	const std::array<const T *, 3> tables = { &red, &green, &blue };
	RGB<double> gains;

	for (unsigned int c = 0; c < 3; c++) {
		double area = 0.0;
		double inverse = 0.0;

		for (unsigned int y = 0; y < gridSize; y++) {
			for (unsigned int x = 0; x < gridSize; x++) {
				double weight = (x == 0 || x == gridSize - 1 ? 0.5 : 1.0) *
						(y == 0 || y == gridSize - 1 ? 0.5 : 1.0);
				double value = static_cast<double>((*tables[c])[y * gridSize + x]);

				area += weight;
				inverse += weight / std::max(value, 1.0);
			}
		}

		gains[c] = area / inverse;
	}

	return gains / gains.g();
}

void Lsc::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	lscAlgo_.queueRequest(context.activeState.lsc, frameContext.lsc,
			      controls);
}

void Lsc::process([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  [[maybe_unused]] const SwIspStats *stats,
		  ControlList &metadata)
{
	lscAlgo_.process(frameContext.lsc, metadata);
}

REGISTER_IPA_ALGORITHM(Lsc, "Lsc")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
