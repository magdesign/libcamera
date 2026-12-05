/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Ideas On Board
 * Copyright (C) 2024-2026, Red Hat Inc.
 *
 * Common image adjustments
 */

#include "adjust.h"

#include <algorithm>
#include <cmath>
#include <numeric>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>

#include "libcamera/internal/matrix.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

constexpr float kDefaultContrast = 1.0f;
constexpr float kDefaultSaturation = 1.0f;

LOG_DEFINE_CATEGORY(IPASoftIspAdjust)

/**
 * \brief Read the tone curve tuning
 *
 * The plain gamma curve leaves the darkest parts of a scene as grey as the
 * light falling into them: lamp light filling the shadows and veiling glare
 * of the lens make indoor pictures look hazy and flat. The tuning can add
 * a black point and an S-curve, both applied to the display values after
 * the gamma curve:
 *
 * - toneContrast: blend of an S-curve (smoothstep) over the straight line,
 *   0 (default) to 1
 * - blackPoint/percentile: fraction of the darkest pixels taken as black,
 *   0 (default) for no black point
 * - blackPoint/strength: share of their brightness taken away, default 1
 * - blackPoint/max: highest black point in display values, default 0.15
 * - blackPoint/zone: share of the brightness of the darkest AWB zone taken
 *   away, 0 (default) for none; the zone means are taken after lens shading
 *   correction, so the vignetted corners don't count as darkest
 * - blackPoint/noiseFloor: list of { gain, level }: the display value that
 *   black comes out at, before the S-curve, at that analogue gain. The
 *   noise of dark areas is clipped at the black level and lifted by the
 *   gamma curve, a grey veil that grows with the gain and that neither
 *   single pixels nor zone means show. The black point is at least this
 *   floor, interpolated over log2 of the gain.
 */
int Adjust::init(IPAContext &context, const ValueNode &tuningData)
{
	toneContrast_ = std::clamp(tuningData["toneContrast"].get<float>(0.0f), 0.0f, 1.0f);
	const ValueNode &blackPoint = tuningData["blackPoint"];
	blackPointPercentile_ = std::clamp(blackPoint["percentile"].get<float>(0.0f), 0.0f, 0.5f);
	blackPointStrength_ = std::clamp(blackPoint["strength"].get<float>(1.0f), 0.0f, 1.0f);
	blackPointMax_ = std::clamp(blackPoint["max"].get<float>(0.15f), 0.0f, 0.5f);
	blackPointZone_ = std::clamp(blackPoint["zone"].get<float>(0.0f), 0.0f, 1.0f);
	noiseFloor_.clear();
	for (const auto &point : blackPoint["noiseFloor"].asList()) {
		const auto gain = point["gain"].get<double>();
		const auto level = point["level"].get<double>();
		if (gain && level && *gain > 0.0)
			noiseFloor_.push_back({ std::log2(*gain), *level });
	}
	std::sort(noiseFloor_.begin(), noiseFloor_.end());

	context.ctrlMap[&controls::Gamma] =
		ControlInfo(0.1f, 10.0f, kDefaultGamma);
	context.ctrlMap[&controls::Contrast] =
		ControlInfo(0.0f, 2.0f, kDefaultContrast);
	if (context.ccmEnabled)
		context.ctrlMap[&controls::Saturation] =
			ControlInfo(0.0f, 2.0f, kDefaultSaturation);
	return 0;
}

int Adjust::configure(IPAContext &context,
		      [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	context.activeState.knobs.gamma = kDefaultGamma;
	context.activeState.knobs.contrast = std::optional<float>();
	context.activeState.knobs.saturation = std::optional<float>();
	blackPoint_ = 0.0f;

	return 0;
}

void Adjust::queueRequest(typename Module::Context &context,
			  [[maybe_unused]] const uint32_t frame,
			  [[maybe_unused]] typename Module::FrameContext &frameContext,
			  const ControlList &controls)
{
	const auto &gamma = controls.get(controls::Gamma);
	if (gamma.has_value()) {
		context.activeState.knobs.gamma = gamma.value();
		LOG(IPASoftIspAdjust, Debug) << "Setting gamma to " << gamma.value();
	}

	const auto &contrast = controls.get(controls::Contrast);
	if (contrast.has_value()) {
		context.activeState.knobs.contrast = contrast;
		LOG(IPASoftIspAdjust, Debug) << "Setting contrast to " << contrast.value();
	}

	const auto &saturation = controls.get(controls::Saturation);
	if (saturation.has_value()) {
		context.activeState.knobs.saturation = saturation;
		LOG(IPASoftIspAdjust, Debug) << "Setting saturation to " << saturation.value();
	}
}

void Adjust::applySaturation(Matrix<float, 3, 3> &matrix, float saturation)
{
	/* https://en.wikipedia.org/wiki/YCbCr#ITU-R_BT.601_conversion */
	const Matrix<float, 3, 3> rgb2ycbcr{
		{ 0.256788235294, 0.504129411765, 0.0979058823529,
		  -0.148223529412, -0.290992156863, 0.439215686275,
		  0.439215686275, -0.367788235294, -0.0714274509804 }
	};
	const Matrix<float, 3, 3> ycbcr2rgb{
		{ 1.16438356164, 0, 1.59602678571,
		  1.16438356164, -0.391762290094, -0.812967647235,
		  1.16438356164, 2.01723214285, 0 }
	};
	const Matrix<float, 3, 3> saturationMatrix{
		{ 1, 0, 0,
		  0, saturation, 0,
		  0, 0, saturation }
	};
	matrix =
		ycbcr2rgb * saturationMatrix * rgb2ycbcr * matrix;
}

void Adjust::prepare(IPAContext &context,
		     [[maybe_unused]] const uint32_t frame,
		     IPAFrameContext &frameContext,
		     DebayerParams *params)
{
	frameContext.gamma = context.activeState.knobs.gamma;
	frameContext.contrast = context.activeState.knobs.contrast;

	auto &saturation = context.activeState.knobs.saturation;
	if (context.ccmEnabled && saturation) {
		applySaturation(context.activeState.combinedMatrix, saturation.value());
		frameContext.saturation = saturation;
	}

	params->gamma = 1.0 / context.activeState.knobs.gamma;
	const float contrast = context.activeState.knobs.contrast.value_or(kDefaultContrast);
	params->contrastExp = tan(std::clamp(contrast * M_PI_4, 0.0, M_PI_2 - 0.00001));

	params->toneBlack = blackPoint_;
	params->toneContrast = toneContrast_;
}

/*
 * The black point follows the darkest blackPointPercentile_ of the pixels.
 * The statistics hold raw luminance, before white balance and the gamma
 * curve: convert it to the display value of a grey surface of that
 * luminance. Limited to blackPointMax_, so that a dark scene is not
 * stretched, and smoothed, so that it does not pump.
 */
void Adjust::updateBlackPoint(const IPAContext &context,
			      const IPAFrameContext &frameContext,
			      const SwIspStats *stats)
{
	if ((blackPointPercentile_ <= 0.0f && blackPointZone_ <= 0.0f &&
	     noiseFloor_.empty()) || !stats->valid)
		return;

	const SwIspStats::Histogram &histogram = stats->yHistogram;
	const double total = std::accumulate(histogram.begin(), histogram.end(), 0.0);
	if (total == 0.0)
		return;

	/* Raw level (8 bits) below which the percentile lies, within a bin. */
	const double binWidth = 256.0 / histogram.size();
	const double wanted = total * blackPointPercentile_;
	double below = 0.0;
	double level = 0.0;
	for (unsigned int i = 0; i < histogram.size(); i++) {
		if (below + histogram[i] >= wanted) {
			level = (i + (wanted - below) / histogram[i]) * binWidth;
			break;
		}
		below += histogram[i];
	}

	const double black = context.activeState.blc.level;
	const double raw = std::max(0.0, (level - black) / (256.0 - black));

	/* Raw luminance of a grey surface relative to its balanced value. */
	const RGB<double> &gains = frameContext.awb.gains;
	const double grey = 0.299 / gains.r() + 0.587 / gains.g() + 0.114 / gains.b();
	if (!std::isfinite(grey) || grey <= 0.0)
		return;

	const double gamma = context.activeState.knobs.gamma;
	const double display = blackPointPercentile_ > 0.0f
			     ? std::pow(std::min(raw / grey, 1.0), 1.0 / gamma) : 0.0;

	/* The darkest zone, after lens shading correction, in display values. */
	double zoneDisplay = 0.0;
	if (blackPointZone_ > 0.0f) {
		const auto &zoneGains = context.activeState.lscZoneGains;
		double darkest = INFINITY;
		for (unsigned int i = 0; i < stats->awbZones.size(); i++) {
			const SwIspStats::AwbZone &zone = stats->awbZones[i];
			if (zone.count == 0)
				continue;
			RGB<double> means{ { zone.r / static_cast<double>(zone.count) - black,
					     zone.g / static_cast<double>(zone.count) - black,
					     zone.b / static_cast<double>(zone.count) - black } };
			means = means.max(0.0);
			means *= zoneGains.size() == stats->awbZones.size()
					 ? zoneGains[i]
					 : context.activeState.lscGains;
			darkest = std::min(darkest, 0.299 * means.r() + 0.587 * means.g() +
							    0.114 * means.b());
		}
		if (std::isfinite(darkest))
			zoneDisplay = std::pow(std::min(darkest / (256.0 - black) / grey, 1.0),
					       1.0 / gamma);
	}

	/* The noise floor at the gain of the frame. */
	double floor = 0.0;
	if (!noiseFloor_.empty() && frameContext.sensor.gain > 0.0) {
		const double g = std::log2(frameContext.sensor.gain);
		if (g <= noiseFloor_.front().first) {
			floor = noiseFloor_.front().second;
		} else if (g >= noiseFloor_.back().first) {
			floor = noiseFloor_.back().second;
		} else {
			for (unsigned int i = 0; i + 1 < noiseFloor_.size(); i++) {
				const auto &[g0, l0] = noiseFloor_[i];
				const auto &[g1, l1] = noiseFloor_[i + 1];
				if (g <= g1) {
					floor = l0 + (l1 - l0) * (g - g0) / (g1 - g0);
					break;
				}
			}
		}
	}

	const float target = std::min({ std::max({ static_cast<float>(blackPointStrength_ * display),
						   static_cast<float>(blackPointZone_ * zoneDisplay),
						   static_cast<float>(floor) }),
				       blackPointMax_ });
	blackPoint_ += 0.5f * (target - blackPoint_);
}

void Adjust::process(IPAContext &context,
		     [[maybe_unused]] const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata)
{
	updateBlackPoint(context, frameContext, stats);

	const auto &gamma = frameContext.gamma;
	metadata.set(controls::Gamma, gamma);
	metadata.set(controls::draft::ToneBlackLevel, blackPoint_);

	const auto &contrast = frameContext.contrast;
	metadata.set(controls::Contrast, contrast.value_or(kDefaultContrast));

	const auto &saturation = frameContext.saturation;
	metadata.set(controls::Saturation, saturation.value_or(kDefaultSaturation));
}

REGISTER_IPA_ALGORITHM(Adjust, "Adjust")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
