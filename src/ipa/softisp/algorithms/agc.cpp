/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Red Hat Inc.
 *
 * Exposure and gain
 */

#include "agc.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <span>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include <libipa/histogram.h>

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftIspExposure)

namespace ipa::softisp::algorithms {

namespace {

class AgcTraits : public AgcMeanLuminance::Traits
{
public:
	AgcTraits(const Histogram &yHist)
		: yHist_(yHist)
	{
	}

	double estimateLuminance(double gain) const override
	{
		/*
		 * \todo Improve by asking the weight of saturating and
		 * non-saturating bins directly from the histogram.
		 */
		double sum = 0;

		for (size_t i = 0; i < yHist_.bins(); i++)
			sum += std::min<double>(yHist_.bins(), i * gain) * yHist_[i];

		return sum / yHist_.total() / yHist_.bins();
	}

private:
	const Histogram &yHist_;
};

} /* namespace */

/*
 * Share of the metering region in the histogram the exposure is chosen
 * from. The rest is the whole picture, so that a face in front of a window
 * is exposed for the face without ignoring the window altogether.
 */
static constexpr double kMeteringRegionShare = 0.75;

/*
 * Statistics are processed long after their frame when the frames are big
 * (about a second for 12 MP on SDM845): skip at most this many in a row
 * that predate the last request.
 */
static constexpr unsigned int kMaxWait = 6;

int Agc::init(IPAContext &context, const ValueNode &tuningData)
{
	context.ctrlMap[&controls::draft::MeteringRegion] =
		ControlInfo(0.0f, 1.0f, 0.0f);

	return agc_.init(tuningData, context.camHelper.get(), {
		.sensorInfo = context.sensorInfo,
		.sensorControls = context.sensorControls,
		.ctrlMap = context.ctrlMap,
	});
}

int Agc::configure(IPAContext &context, [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	requested_.reset();
	waited_ = 0;

	return agc_.configure(context.configuration.agc, context.activeState.agc, {
		.sensorInfo = context.sensorInfo,
		.sensorControls = context.sensorControls,
		.ctrlMap = context.ctrlMap,
	});
}

void Agc::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	const auto &region = controls.get(controls::draft::MeteringRegion);
	if (region) {
		const std::span<const float, 4> &r = *region;
		if (r[2] > 0.0f && r[3] > 0.0f)
			context.activeState.meteringRegion = { r[0], r[1], r[2], r[3] };
		else
			context.activeState.meteringRegion.reset();
	}

	agc_.queueRequest(context.configuration.agc, context.activeState.agc, frameContext.agc, controls);
}

/*
 * Add the luminance of the AWB zones under the metering region to the
 * histogram, with kMeteringRegionShare of the total weight: mean and
 * constraints of the AGC then mostly follow the region.
 */
static void addMeteringRegion(SwIspStats::Histogram &histogram,
			      const SwIspStats *stats,
			      const std::array<float, 4> &region)
{
	static constexpr unsigned int kX = SwIspStats::kAwbZonesX;
	static constexpr unsigned int kY = SwIspStats::kAwbZonesY;

	const unsigned int x0 = std::clamp<int>(std::floor(region[0] * kX), 0, kX - 1);
	const unsigned int y0 = std::clamp<int>(std::floor(region[1] * kY), 0, kY - 1);
	const unsigned int x1 = std::clamp<int>(std::ceil((region[0] + region[2]) * kX), x0 + 1, kX);
	const unsigned int y1 = std::clamp<int>(std::ceil((region[1] + region[3]) * kY), y0 + 1, kY);

	SwIspStats::Histogram zones{};
	uint64_t zoneTotal = 0;
	for (unsigned int y = y0; y < y1; y++) {
		for (unsigned int x = x0; x < x1; x++) {
			const SwIspStats::AwbZone &zone = stats->awbZones[y * kX + x];
			if (!zone.count)
				continue;
			const double luma = (0.299 * zone.r + 0.587 * zone.g +
					     0.114 * zone.b) / zone.count;
			const unsigned int bin = std::min<unsigned int>(
				luma * histogram.size() / 256.0, histogram.size() - 1);
			zones[bin] += zone.count;
			zoneTotal += zone.count;
		}
	}
	if (!zoneTotal)
		return;

	uint64_t total = 0;
	for (uint32_t count : histogram)
		total += count;
	if (!total)
		return;

	/*
	 * Scale the two so that the region holds its share of a total that
	 * stays about the size of the frame's histogram.
	 */
	const double zoneScale = kMeteringRegionShare * total / zoneTotal;
	for (unsigned int i = 0; i < histogram.size(); i++)
		histogram[i] = histogram[i] * (1.0 - kMeteringRegionShare) +
			       zones[i] * zoneScale;
}

/*
 * Does the frame show the exposure and gain last requested? The sensor
 * rounds them a little (gain codes), and may clip them: after kMaxWait
 * statistics the frame counts as showing them anyway.
 */
bool Agc::applied(const IPAFrameContext &frameContext)
{
	if (!requested_ || !frameContext.sensor.gain)
		return true;

	const auto &[exposure, gain] = *requested_;
	const bool same =
		std::abs(static_cast<double>(frameContext.sensor.exposure) - exposure) <=
			std::max(1.0, 0.02 * exposure) &&
		std::abs(frameContext.sensor.gain / gain - 1.0) <= 0.05;

	if (same || ++waited_ > kMaxWait) {
		if (!same)
			LOG(IPASoftIspExposure, Debug)
				<< "Requested " << exposure << " / " << gain
				<< ", frame has " << frameContext.sensor.exposure
				<< " / " << frameContext.sensor.gain << ": going on";
		waited_ = 0;
		return true;
	}

	LOG(IPASoftIspExposure, Debug)
		<< "Statistics predate the request of " << exposure << " / "
		<< gain << " (frame has " << frameContext.sensor.exposure << " / "
		<< frameContext.sensor.gain << "), waiting";
	return false;
}

void Agc::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, [[maybe_unused]] DebayerParams *params)
{
	agc_.prepare(context.activeState.agc, frameContext.agc);
}

void Agc::process(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  const SwIspStats *stats,
		  ControlList &metadata)
{
	/*
	 * Autofocus compares contrast, which includes noise, at one gain.
	 * Statistics of frames that predate the last request only show what
	 * is already corrected: following them would correct again, and the
	 * exposure would swing between too dark and too bright.
	 */
	if (stats->valid && !context.activeState.af.locked && applied(frameContext)) {
		/* \todo The histogram should come already adjusted. */
		auto histogram = stats->yHistogram;

		if (context.activeState.meteringRegion)
			addMeteringRegion(histogram, stats,
					  *context.activeState.meteringRegion);

		const unsigned int blackLevelHistIdx =
			context.activeState.blc.level * histogram.size() / 256;
		for (unsigned int i = 0; i < blackLevelHistIdx; i++)
			histogram[blackLevelHistIdx] += histogram[i];

		Histogram yHist({ histogram.begin() + blackLevelHistIdx, histogram.end() });

		agc_.process(context.configuration.agc, context.activeState.agc, frameContext.agc, {{
			.traits = AgcTraits(yHist),
			.yHist = yHist,
			.exposure = frameContext.sensor.exposure,
			.gain = frameContext.sensor.gain,
		}}, metadata);
	}

	/*
	 * The IPA sends the exposure and gain of the frame context with every
	 * frame. They were filled in by prepare(), before the frame went to
	 * the ISP: frames prepared before the last statistics carry the
	 * values from before them, and would send the sensor back to those,
	 * the exposure would then alternate between old and new. Send the
	 * latest automatic values instead, with the frame length to fit.
	 */
	agc_.prepare(context.activeState.agc, frameContext.agc);
	agc_.process(context.configuration.agc, context.activeState.agc, frameContext.agc, {}, metadata);

	if (stats->valid && !context.activeState.af.locked)
		requested_ = { frameContext.agc.exposure, frameContext.agc.gain };

	/*
	 * The AGC metadata holds the exposure and gain computed for this
	 * frame, but this IPA sends them to the sensor only when the frame's
	 * statistics are processed, and the sensor applies them its delay
	 * later. Report what the sensor applied to this frame instead, as
	 * tracked by the pipeline handler's delayed controls: without this the
	 * metadata leads the image by three frames on the IMX363 of the Poco F1.
	 */
	if (frameContext.sensor.gain > 0.0) {
		const utils::Duration lineDuration = context.configuration.agc.lineDuration;
		metadata.set(controls::ExposureTime,
			     utils::Duration(lineDuration * frameContext.sensor.exposure)
				     .get<std::micro>());
		metadata.set(controls::AnalogueGain,
			     static_cast<float>(frameContext.sensor.gain));
	}
}

REGISTER_IPA_ALGORITHM(Agc, "Agc")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
