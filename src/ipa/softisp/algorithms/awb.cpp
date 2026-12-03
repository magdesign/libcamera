/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024-2026 Red Hat Inc.
 *
 * Auto white balance
 */

#include "awb.h"

#include <algorithm>
#include <cmath>
#include <stdint.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftIspAwb)

namespace ipa::softisp::algorithms {

/*
 * \todo Replace it with a proper Lux algorithm
 */
static constexpr unsigned int kDefaultLux = 500;

/* Fewer pixels than this make a zone too noisy for the grey search. */
static constexpr uint32_t kMinZoneCount = 16;
/* Zones darker than this (8 bits above black) are mostly noise. */
static constexpr double kMinZoneGreen = 2.0;

class SoftIspAwbStats final : public AwbStats
{
public:
	SoftIspAwbStats() = default;

	SoftIspAwbStats(const RGB<double> &rgbMeans)
	{
		rgbMeans_ = rgbMeans;

		rg_ = rgbMeans_.r() / rgbMeans_.g();
		bg_ = rgbMeans_.b() / rgbMeans_.g();
	}

	double computeColourError(const RGB<double> &gains) const override
	{
		/*
		 * Compute the sum of the squared colour error (non-greyness) as
		 * it appears in the log likelihood equation.
		 */
		double deltaR = gains.r() * rg_ - 1.0;
		double deltaB = gains.b() * bg_ - 1.0;
		double delta2 = deltaR * deltaR + deltaB * deltaB;

		return delta2;
	}

	RGB<double> rgbMeans() const override
	{
		return rgbMeans_;
	}

	bool valid() const override
	{
		/* Minimum mean value below which AWB can't operate. */
		constexpr double minValue = 0.2;

		return rgbMeans_.r() > minValue || rgbMeans_.g() > minValue ||
		       rgbMeans_.b() > minValue;
	}

private:
	RGB<double> rgbMeans_;
	double rg_;
	double bg_;
};

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
/**
 * \brief Read the tuning
 *
 * Besides the settings of the libipa AWB algorithm, the tuning may enable a
 * grey search in the AWB zones:
 *
 * - greyDistance: largest distance, in log(R/G), log(B/G), of a zone from
 *   the colour of grey surfaces under the light sources of the colourGains
 *   curve (the locus) to count as grey; 0 (default) disables the search
 * - greyMinWeight: share of the zone weight that must be grey, otherwise
 *   all zones are averaged and moved onto the locus, default 0.02
 */
int Awb::init(IPAContext &context, const ValueNode &tuningData)
{
	greyDistance_ = tuningData["greyDistance"].get<double>(0.0);
	greyMinWeight_ = tuningData["greyMinWeight"].get<double>(0.02);

	locus_.clear();
	if (greyDistance_ > 0.0) {
		for (const auto &point : tuningData["colourGains"].asList()) {
			auto gains = point["gains"].get<std::vector<double>>();
			if (!gains || gains->size() != 2 || (*gains)[0] <= 0.0 ||
			    (*gains)[1] <= 0.0)
				continue;
			locus_.push_back({ -std::log((*gains)[0]), -std::log((*gains)[1]) });
		}
		if (locus_.size() < 2) {
			LOG(IPASoftIspAwb, Warning)
				<< "Grey search needs at least two colourGains, disabled";
			greyDistance_ = 0.0;
		}
	}

	return awbAlgo_.init(tuningData, context.ctrlMap);
}

/*
 * Distance of (lr, lb) from the locus, a polyline through the colourGains
 * points; with project, (lr, lb) is moved onto the nearest locus point.
 */
double Awb::locusDistance(double &lr, double &lb, bool project) const
{
	double best = INFINITY;
	double bestLr = lr;
	double bestLb = lb;

	for (unsigned int i = 0; i + 1 < locus_.size(); i++) {
		const LocusPoint &a = locus_[i];
		const LocusPoint &b = locus_[i + 1];
		const double dr = b.lr - a.lr;
		const double db = b.lb - a.lb;
		const double length2 = dr * dr + db * db;
		double t = length2 > 0.0 ? ((lr - a.lr) * dr + (lb - a.lb) * db) / length2 : 0.0;
		t = std::clamp(t, 0.0, 1.0);
		const double pr = a.lr + t * dr;
		const double pb = a.lb + t * db;
		const double d = std::hypot(lr - pr, lb - pb);
		if (d < best) {
			best = d;
			bestLr = pr;
			bestLb = pb;
		}
	}

	if (project) {
		lr = bestLr;
		lb = bestLb;
	}
	return best;
}

/*
 * Grey world takes the mean colour of the scene for the colour of the
 * light, so a room full of wood and bricks turns blue. Average only the
 * zones whose colour lies near the locus instead, weighted by brightness
 * and closeness to it: grey floors, white walls and paper. Without enough
 * of them, average all zones and move the result onto the locus, so that
 * the gains never leave the colours of real light sources.
 *
 * Returns the means of a grey surface, green 1.0, or nothing when the grey
 * search is disabled.
 */
std::optional<RGB<double>> Awb::greySearch(const IPAContext &context,
					   const SwIspStats *stats) const
{
	if (greyDistance_ <= 0.0)
		return std::nullopt;

	const double black = context.activeState.blc.level;
	const auto &zoneGains = context.activeState.lscZoneGains;
	double all = 0.0, allLr = 0.0, allLb = 0.0;
	double grey = 0.0, greyLr = 0.0, greyLb = 0.0;

	for (unsigned int i = 0; i < stats->awbZones.size(); i++) {
		const SwIspStats::AwbZone &zone = stats->awbZones[i];
		if (zone.count < kMinZoneCount)
			continue;

		RGB<double> means{ { zone.r / static_cast<double>(zone.count) - black,
				     zone.g / static_cast<double>(zone.count) - black,
				     zone.b / static_cast<double>(zone.count) - black } };
		if (means.g() < kMinZoneGreen || means.r() <= 0.0 || means.b() <= 0.0)
			continue;

		/* The statistics are gathered before lens shading correction. */
		means *= zoneGains.size() == stats->awbZones.size()
				 ? zoneGains[i]
				 : context.activeState.lscGains;

		double lr = std::log(means.r() / means.g());
		double lb = std::log(means.b() / means.g());
		const double weight = means.g();

		all += weight;
		allLr += weight * lr;
		allLb += weight * lb;

		const double d = locusDistance(lr, lb, false);
		if (d >= greyDistance_)
			continue;

		const double w = weight * (1.0 - d / greyDistance_);
		grey += w;
		greyLr += w * lr;
		greyLb += w * lb;
	}

	if (all <= 0.0)
		return std::nullopt;

	double lr;
	double lb;
	if (grey >= greyMinWeight_ * all) {
		lr = greyLr / grey;
		lb = greyLb / grey;
	} else {
		lr = allLr / all;
		lb = allLb / all;
		locusDistance(lr, lb, true);
	}

	return RGB<double>{ { std::exp(lr), 1.0, std::exp(lb) } };
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int Awb::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	return awbAlgo_.configure(context.activeState.awb);
}

/**
 * \copydoc libcamera::ipa::Algorithm::queueRequest
 */
void Awb::queueRequest(IPAContext &context, const uint32_t frame,
		       IPAFrameContext &frameContext,
		       const ControlList &controls)
{
	awbAlgo_.queueRequest(context.activeState.awb, frame, frameContext.awb,
			      controls);
}

/**
 * \copydoc libcamera::ipa::Algorithm::prepare
 */
void Awb::prepare(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  DebayerParams *params)
{
	awbAlgo_.prepare(context.activeState.awb, frameContext.awb);

	params->gains = frameContext.awb.gains;
}

SoftIspAwbStats Awb::calculateRgbMeans(IPAContext &context,
				       const SwIspStats *stats) const
{
	if (!stats->valid)
		return {};

	const uint8_t blackLevel = context.activeState.blc.level;

	const uint64_t nPixels = stats->numPixels_;

	/*
	 * In the unlikely case where all pixels are saturated, return invalid
	 * statistics. This shouldn't happen in normal conditions but can be
	 * triggered by severe over-exposure.
	 */
	if (!nPixels)
		return {};

	/*
	 * Black level must be subtracted to get the correct AWB ratios, they
	 * would be off if they were computed from the whole brightness range
	 * rather than from the sensor range.
	 */
	const uint64_t offset = blackLevel * nPixels;
	const uint64_t minValid = 1;

	/*
	 * Make sure the sums are at least minValid, while preventing unsigned
	 * integer underflow.
	 */
	const RGB<uint64_t> sum = stats->sum_.max(offset + minValid) - offset;

	RGB<double> rgbMeans = { { static_cast<double>(sum.r()) / nPixels,
				   static_cast<double>(sum.g()) / nPixels,
				   static_cast<double>(sum.b()) / nPixels } };

	/*
	 * The statistics are gathered before the lens shading correction,
	 * which raises red more than green and blue towards the edges. Balance
	 * the corrected image, not the shaded one.
	 */
	rgbMeans *= context.activeState.lscGains;

	const SoftIspAwbStats frameStats(rgbMeans);
	if (!frameStats.valid())
		return frameStats;

	auto grey = greySearch(context, stats);
	if (!grey)
		return frameStats;

	return SoftIspAwbStats(*grey * rgbMeans.g());
}

/**
 * \copydoc libcamera::ipa::Algorithm::process
 */
void Awb::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, const SwIspStats *stats,
		  ControlList &metadata)
{
	SoftIspAwbStats awbStats = calculateRgbMeans(context, stats);

	awbAlgo_.process(context.activeState.awb, frameContext.awb, awbStats,
			 kDefaultLux, metadata);
}

REGISTER_IPA_ALGORITHM(Awb, "Awb")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
