/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024-2026 Red Hat Inc.
 *
 * Auto white balance
 */

#include "awb.h"

#include <algorithm>
#include <array>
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
 * - greyBrightness: a zone weighs its brightness to this power: 1 (default)
 *   lets the bright parts of the picture decide, 0 counts every zone the
 *   same, so the light on most of the picture decides
 * - skinTone: colour of skin relative to a grey surface in the same light,
 *   as log(R/G), log(B/G) of the raw sensor colours, default 0.39, -0.37
 *   (light to medium skin through the inverse of a typical CCM). With a
 *   metering region (controls::draft::MeteringRegion, a face) the light is
 *   estimated partly from the region, taken for skin, and partly from the
 *   grey search. Skin tones differ along nearly the same line as light
 *   sources do, so the region alone could not tell dark skin from warm
 *   light.
 * - skinShare: share of the region in that estimate, default 0.5. A front
 *   camera wants more: a face in lamp light in front of a window is the
 *   subject, and the window fills most of the grey search.
 * - greyCentre: weight of the zones falls off from the centre of the
 *   picture as exp(-greyCentre * d²), d = 1 at the middle of an edge; 0
 *   (default) is no preference. For a front camera: with the face in the
 *   middle and a window or a lamp behind it, the light on the face decides,
 *   not the brighter background
 * - warmthReference: colour temperature in K below which the light is only
 *   partly corrected, as cameras do to keep the mood of warm light; 0
 *   (default) corrects every light fully. Needs the grey search.
 * - warmthKeep: share of the difference to warmthReference, in mired, kept
 *   as a cast: 0.5 renders a 2950 K light like a 3700 K one with a 5000 K
 *   reference
 */
int Awb::init(IPAContext &context, const ValueNode &tuningData)
{
	greyDistance_ = tuningData["greyDistance"].get<double>(0.0);
	greyMinWeight_ = tuningData["greyMinWeight"].get<double>(0.02);
	greyBrightness_ = std::clamp(tuningData["greyBrightness"].get<double>(1.0), 0.0, 1.0);
	greyCentre_ = std::max(tuningData["greyCentre"].get<double>(0.0), 0.0);
	auto skin = tuningData["skinTone"].get<std::vector<double>>();
	if (skin && skin->size() == 2) {
		skinLr_ = (*skin)[0];
		skinLb_ = (*skin)[1];
	}
	skinShare_ = std::clamp(tuningData["skinShare"].get<double>(0.5), 0.0, 1.0);
	const double reference = tuningData["warmthReference"].get<double>(0.0);
	warmthReference_ = reference > 0.0 ? 1e6 / reference : 0.0;
	warmthKeep_ = std::clamp(tuningData["warmthKeep"].get<double>(0.0), 0.0, 1.0);

	locus_.clear();
	if (greyDistance_ > 0.0) {
		for (const auto &point : tuningData["colourGains"].asList()) {
			auto gains = point["gains"].get<std::vector<double>>();
			const double ct = point["ct"].get<double>(0.0);
			if (!gains || gains->size() != 2 || (*gains)[0] <= 0.0 ||
			    (*gains)[1] <= 0.0 || ct <= 0.0)
				continue;
			locus_.push_back({ -std::log((*gains)[0]), -std::log((*gains)[1]),
					   1e6 / ct });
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
 * Colour temperature, in mired, of the locus point nearest to (lr, lb),
 * interpolated along the segment it lies on.
 */
double Awb::locusMired(double lr, double lb) const
{
	double best = INFINITY;
	double mired = locus_.front().mired;

	for (unsigned int i = 0; i + 1 < locus_.size(); i++) {
		const LocusPoint &a = locus_[i];
		const LocusPoint &b = locus_[i + 1];
		const double dr = b.lr - a.lr;
		const double db = b.lb - a.lb;
		const double length2 = dr * dr + db * db;
		double t = length2 > 0.0 ? ((lr - a.lr) * dr + (lb - a.lb) * db) / length2 : 0.0;
		t = std::clamp(t, 0.0, 1.0);
		const double d = std::hypot(lr - (a.lr + t * dr), lb - (a.lb + t * db));
		if (d < best) {
			best = d;
			mired = a.mired + t * (b.mired - a.mired);
		}
	}

	return mired;
}

/* The locus point at a colour temperature in mired, clamped to its ends. */
void Awb::locusAt(double mired, double &lr, double &lb) const
{
	const LocusPoint *a = &locus_.front();
	const LocusPoint *b = &locus_.back();

	for (unsigned int i = 0; i + 1 < locus_.size(); i++) {
		const double lo = std::min(locus_[i].mired, locus_[i + 1].mired);
		const double hi = std::max(locus_[i].mired, locus_[i + 1].mired);
		if (mired >= lo && mired <= hi) {
			a = &locus_[i];
			b = &locus_[i + 1];
			break;
		}
	}

	double t = b->mired != a->mired ? (mired - a->mired) / (b->mired - a->mired) : 0.0;
	t = std::clamp(t, 0.0, 1.0);
	lr = a->lr + t * (b->lr - a->lr);
	lb = a->lb + t * (b->lb - a->lb);
}

/*
 * Correct light warmer than warmthReference only partly: move the colour
 * that is made neutral along the locus towards the reference, so that a
 * share of the warm cast stays, as the eye sees it under such light.
 */
void Awb::keepWarmth(double &lr, double &lb) const
{
	if (warmthReference_ <= 0.0 || warmthKeep_ <= 0.0)
		return;

	const double mired = locusMired(lr, lb);
	if (mired <= warmthReference_)
		return;

	const double render = mired - warmthKeep_ * (mired - warmthReference_);
	double fromLr, fromLb, toLr, toLb;
	locusAt(mired, fromLr, fromLb);
	locusAt(render, toLr, toLb);
	lr += toLr - fromLr;
	lb += toLb - fromLb;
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
		double weight = std::pow(means.g(), greyBrightness_);
		if (greyCentre_ > 0.0) {
			const double dx = (i % SwIspStats::kAwbZonesX + 0.5) * 2.0 /
					  SwIspStats::kAwbZonesX - 1.0;
			const double dy = (i / SwIspStats::kAwbZonesX + 0.5) * 2.0 /
					  SwIspStats::kAwbZonesY - 1.0;
			weight *= std::exp(-greyCentre_ * (dx * dx + dy * dy));
		}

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

	/* A face: part of the estimate comes from its skin. */
	if (context.activeState.meteringRegion) {
		static constexpr unsigned int kX = SwIspStats::kAwbZonesX;
		static constexpr unsigned int kY = SwIspStats::kAwbZonesY;
		const std::array<float, 4> &region = *context.activeState.meteringRegion;
		/* The middle of the region: without hair, hat and background. */
		const double rx = region[0] + 0.2 * region[2];
		const double ry = region[1] + 0.2 * region[3];
		const double rw = 0.6 * region[2];
		const double rh = 0.6 * region[3];
		const unsigned int x0 = std::clamp<int>(std::floor(rx * kX), 0, kX - 1);
		const unsigned int y0 = std::clamp<int>(std::floor(ry * kY), 0, kY - 1);
		const unsigned int x1 = std::clamp<int>(std::ceil((rx + rw) * kX), x0 + 1, kX);
		const unsigned int y1 = std::clamp<int>(std::ceil((ry + rh) * kY), y0 + 1, kY);

		double skin = 0.0, skinLr = 0.0, skinLb = 0.0;
		for (unsigned int y = y0; y < y1; y++) {
			for (unsigned int x = x0; x < x1; x++) {
				const unsigned int i = y * kX + x;
				const SwIspStats::AwbZone &zone = stats->awbZones[i];
				if (zone.count < kMinZoneCount)
					continue;

				RGB<double> means{ { zone.r / static_cast<double>(zone.count) - black,
						     zone.g / static_cast<double>(zone.count) - black,
						     zone.b / static_cast<double>(zone.count) - black } };
				if (means.g() < kMinZoneGreen || means.r() <= 0.0 || means.b() <= 0.0)
					continue;

				means *= zoneGains.size() == stats->awbZones.size()
						 ? zoneGains[i]
						 : context.activeState.lscGains;

				skin += means.g();
				skinLr += means.g() * std::log(means.r() / means.g());
				skinLb += means.g() * std::log(means.b() / means.g());
			}
		}

		if (skin > 0.0) {
			double faceLr = skinLr / skin - skinLr_;
			double faceLb = skinLb / skin - skinLb_;
			locusDistance(faceLr, faceLb, true);
			lr += (faceLr - lr) * skinShare_;
			lb += (faceLb - lb) * skinShare_;
		}
	}

	keepWarmth(lr, lb);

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
