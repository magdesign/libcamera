/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast detection autofocus for the software ISP
 */

#include "af.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include <linux/v4l2-controls.h>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace ipa::softisp::algorithms {

/**
 * \class Af
 * \brief Contrast detection autofocus
 *
 * The algorithm measures the contrast of the centre of the image, using the
 * sharpness statistic of the software ISP normalised by the luminance, and
 * searches for the lens position that maximises it.
 *
 * A search climbs the contrast curve from the current lens position: it
 * steps the lens in one direction while the contrast rises, turns around if
 * the first step makes it worse, and stops two steps past the peak. A
 * parabola through the logarithms of the contrast at the best position and
 * its two neighbours (a Gaussian through the three values) then places the
 * lens between the steps. Starting where the lens already is keeps the
 * search short and avoids sweeping the whole range, which is visible as the
 * preview going out of focus. When the contrast does not change noticeably
 * the search keeps walking to the end of the range, and then explores the
 * other side of the starting position.
 *
 * Each lens position is evaluated on the next statistics frame, which the
 * software ISP produces every kStatPerNumFrames frames. This leaves the lens
 * time to settle.
 *
 * In continuous mode the contrast at the focused position is monitored. When
 * it changes by more than the drop ratio for a few statistics frames in a
 * row, the subject or the scene has changed. The algorithm then waits for
 * the contrast and luminance to be stable again before it searches, so that
 * moving the camera does not make the lens hunt.
 *
 * An AfTrigger start searches from the current position. When focus is
 * already good, this takes three statistics frames.
 *
 * Tuning parameters (all optional):
 * - map: piecewise linear function from dioptres to lens driver positions,
 *   used for the LensPosition control and metadata
 * - scanRange: [min, max] lens positions to search, defaults to the
 *   positions for 0 and 10 dioptres
 * - step: fine search step in lens positions; the search first climbs the
 *   contrast curve in steps twice as large, then samples the two fine
 *   neighbours of the best coarse position
 * - defaultPosition: lens position for searches without a clear contrast
 *   peak, defaults to the start of the scan range; usually infinity focus,
 *   as flat contrast mostly comes from distant or featureless scenes
 * - dropRatio, dropFrames: in continuous mode, refocus when the contrast
 *   falls below dropRatio times the focused contrast (or rises above it
 *   divided by dropRatio) for dropFrames statistics
 * - phaseDetection: for sensors that send phase detection data, the lens
 *   steps per pixel of disparity (stepsPerPixel), the confidences followed
 *   (minConfidence) and given up (lowConfidence), the disparity in focus
 *   (focusedShift, around shiftOffset, the disparity at the sharpest lens
 *   position) and to refocus (refocusShift for refocusFrames measurements),
 *   optionally shiftToSteps, a curve from the disparity (less shiftOffset)
 *   to the lens steps from focus, for lenses where they are not
 *   proportional,
 *   the measurements skipped after a move (settleFrames) and the lens
 *   moves per focus (maxMoves)
 */

LOG_DEFINE_CATEGORY(IPASoftIspAf)

namespace {

constexpr double kMaxDioptre = 10.0;

/*
 * A search whose best contrast is not this much above its worst has failed.
 * In dim light, noise makes up most of the contrast measure: a subject at
 * mid distance in a dim room peaked only 3% to 6% above it.
 */
constexpr double kMinContrastRange = 1.03;

/*
 * A peak counts once the best contrast is this much above the lowest one
 * seen. Lower values let measurement noise in the flat, blurred parts of the
 * contrast curve pass for a peak. Real scenes measured on the IMX363 give
 * 1.1 to 2 between the best and the worst position, with 1.5% noise.
 */
constexpr double kPeakRatio = 1.2;

/* Contrast below this fraction of the best counts as past the peak */
constexpr double kWorseRatio = 0.92;

/* The first step turns around when it lowers the contrast below this */
constexpr double kFirstStepRatio = 0.9;

/*
 * Relative contrast change between two statistics for the scene to count as
 * stable; a hand held camera varies it by a few percent.
 */
constexpr double kStableChange = 0.1;

/*
 * Relative change of the exposure (exposure time times gain) between two
 * statistics for it to count as settled. While the exposure adapts to a new
 * scene the contrast changes with it, and a search would climb towards
 * whichever end it happens to move to.
 */
constexpr double kStableExposureChange = 0.04;

/*
 * A search is abandoned when the exposure moves this much from its start,
 * at most kMaxAborts times before each successful search.
 */
constexpr double kSearchExposureChange = 0.08;
constexpr unsigned int kMaxAborts = 2;

/* Statistics to wait at most for a stable scene before refocusing anyway */
constexpr unsigned int kMaxWait = 15;

/*
 * Phase detection frames in a row below the low confidence after which the
 * contrast search focuses instead (dark or featureless scenes).
 */
constexpr unsigned int kPhaseUnusableFrames = 10;

} /* namespace */

Af::Af()
	: scanMin_(0), scanMax_(0), defaultPos_(-1), step_(0), dropRatio_(0.75),
	  dropFrames_(3),
	  hasLens_(false), lensMin_(0), lensMax_(0),
	  mode_(controls::AfModeContinuous), phase_(Phase::Idle),
	  afState_(controls::AfStateIdle), position_(0), startPos_(0), dir_(1),
	  reversed_(false), bestPos_(0), bestScore_(0.0), lowestScore_(0.0),
	  worseCount_(0),
	  focusedScore_(0.0), focusedLuma_(0.0), lastScore_(0.0), exposure_(0.0),
	  searchExposure_(0.0), lastExposure_(0.0), abortsLeft_(kMaxAborts),
	  dropCount_(0), waitCount_(0), locked_(false), skip_(false),
	  pdFrames_(0), pdUnusable_(0), pdSettle_(0), pdMoves_(0),
	  pdMoveFrame_(0), pdOutside_(0)
{
	pd_ = { 300.0, 0.5, 0.2, 0.3, 1.0, 3, 2, 4, 0.0 };
}

int Af::init(IPAContext &context, const ValueNode &tuningData)
{
	if (tuningData.contains("map")) {
		auto map = tuningData["map"].get<Pwl>();
		if (!map) {
			LOG(IPASoftIspAf, Error) << "Invalid 'map'";
			return -EINVAL;
		}
		dioptreToPosition_ = std::move(*map);
	}

	auto range = tuningData["scanRange"].get<std::vector<int32_t>>();
	if (range && range->size() == 2) {
		scanMin_ = (*range)[0];
		scanMax_ = (*range)[1];
	}

	step_ = tuningData["step"].get<int32_t>(0);
	defaultPos_ = tuningData["defaultPosition"].get<int32_t>(-1);
	dropRatio_ = tuningData["dropRatio"].get<double>(0.75);
	dropFrames_ = tuningData["dropFrames"].get<uint32_t>(3);

	const ValueNode &pd = tuningData["phaseDetection"];
	pd_.stepsPerPixel = pd["stepsPerPixel"].get<double>(pd_.stepsPerPixel);
	pd_.minConfidence = pd["minConfidence"].get<double>(pd_.minConfidence);
	pd_.lowConfidence = pd["lowConfidence"].get<double>(pd_.lowConfidence);
	pd_.focusedShift = pd["focusedShift"].get<double>(pd_.focusedShift);
	pd_.refocusShift = pd["refocusShift"].get<double>(pd_.refocusShift);
	pd_.refocusFrames = pd["refocusFrames"].get<uint32_t>(pd_.refocusFrames);
	pd_.settleFrames = pd["settleFrames"].get<uint32_t>(pd_.settleFrames);
	pd_.maxMoves = pd["maxMoves"].get<uint32_t>(pd_.maxMoves);
	pd_.shiftOffset = pd["shiftOffset"].get<double>(pd_.shiftOffset);
	if (pd.contains("shiftToSteps")) {
		auto curve = pd["shiftToSteps"].get<Pwl>();
		if (!curve || curve->size() < 2) {
			LOG(IPASoftIspAf, Error) << "Invalid 'phaseDetection.shiftToSteps'";
			return -EINVAL;
		}
		shiftToSteps_ = std::move(*curve);
	}

	/*
	 * Advertise the controls already, applications check them before the
	 * camera is configured. configure() refines LensPosition from the lens,
	 * or removes the controls if the camera turns out to have no lens.
	 */
	Pwl::Interval dioptres = dioptreToPosition_.empty()
					 ? Pwl::Interval(0.0, kMaxDioptre)
					 : dioptreToPosition_.domain();
	context.ctrlMap[&controls::AfMode] =
		ControlInfo(controls::AfModeValues, ControlValue(controls::AfModeContinuous));
	context.ctrlMap[&controls::AfTrigger] = ControlInfo(controls::AfTriggerValues);
	context.ctrlMap[&controls::LensPosition] =
		ControlInfo(static_cast<float>(dioptres.start),
			    static_cast<float>(dioptres.end),
			    static_cast<float>(dioptres.start));

	return 0;
}

int Af::configure(IPAContext &context,
		  [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	const auto &lensControls = context.lensControls;
	auto it = lensControls.find(V4L2_CID_FOCUS_ABSOLUTE);
	hasLens_ = it != lensControls.end();

	if (!hasLens_) {
		context.ctrlMap.erase(&controls::AfMode);
		context.ctrlMap.erase(&controls::AfTrigger);
		context.ctrlMap.erase(&controls::LensPosition);
		return 0;
	}

	lensMin_ = it->second.min().get<int32_t>();
	lensMax_ = it->second.max().get<int32_t>();

	/* Without a calibrated map, spread 0 to kMaxDioptre over the range. */
	if (dioptreToPosition_.empty())
		dioptreToPosition_ = Pwl({ Pwl::Point({ 0.0, static_cast<double>(lensMin_) }),
					   Pwl::Point({ kMaxDioptre, static_cast<double>(lensMax_) }) });

	auto [inverse, ok] = dioptreToPosition_.inverse();
	if (!ok) {
		LOG(IPASoftIspAf, Error) << "Lens map is not invertible";
		return -EINVAL;
	}
	positionToDioptre_ = std::move(inverse);

	if (scanMin_ >= scanMax_) {
		scanMin_ = std::lround(dioptreToPosition_.eval(0.0));
		scanMax_ = std::lround(dioptreToPosition_.eval(kMaxDioptre));
	}
	scanMin_ = std::clamp(scanMin_, lensMin_, lensMax_);
	scanMax_ = std::clamp(scanMax_, lensMin_, lensMax_);
	if (defaultPos_ < 0)
		defaultPos_ = scanMin_;
	defaultPos_ = std::clamp(defaultPos_, scanMin_, scanMax_);
	if (step_ <= 0)
		step_ = std::max((scanMax_ - scanMin_) / 12, 1);

	Pwl::Interval dioptres = dioptreToPosition_.domain();
	context.ctrlMap[&controls::AfMode] =
		ControlInfo(controls::AfModeValues, ControlValue(controls::AfModeContinuous));
	context.ctrlMap[&controls::AfTrigger] =
		ControlInfo(controls::AfTriggerValues);
	context.ctrlMap[&controls::LensPosition] =
		ControlInfo(static_cast<float>(dioptres.start),
			    static_cast<float>(dioptres.end),
			    static_cast<float>(positionToDioptre_.eval(scanMin_)));

	/*
	 * Start at the default position and search once the exposure has
	 * settled, as for any change of scene. The lens is only moved once
	 * streaming starts.
	 */
	mode_ = controls::AfModeContinuous;
	moveTo(context, defaultPos_);
	abortsLeft_ = kMaxAborts;
	wait(0.0);

	/* phase detection data only come once the stream runs */
	pdFrames_ = 0;
	pdUnusable_ = 0;
	pdSettle_ = 0;
	pdMoves_ = 0;
	pdOutside_ = 0;

	LOG(IPASoftIspAf, Debug)
		<< "Lens " << lensMin_ << "-" << lensMax_ << ", scan "
		<< scanMin_ << "-" << scanMax_ << " step " << step_;

	return 0;
}

void Af::startSearch()
{
	/*
	 * Hold the exposure while searching: the contrast measure includes
	 * the noise, which changes with the gain.
	 */
	locked_ = true;
	phase_ = Phase::Search;
	afState_ = controls::AfStateScanning;
	startPos_ = position_;
	dir_ = position_ + 2 * step_ <= scanMax_ ? 1 : -1;
	reversed_ = false;
	refining_ = false;
	refine_.clear();
	scores_.clear();
	bestScore_ = 0.0;
	lowestScore_ = 0.0;
	bestPos_ = position_;
	worseCount_ = 0;
	dropCount_ = 0;
	waitCount_ = 0;
	searchExposure_ = exposure_;
	skip_ = false;
}

void Af::moveTo(IPAContext &context, int32_t position)
{
	position_ = std::clamp(position, lensMin_, lensMax_);
	context.activeState.lens.position = position_;
}

void Af::queueRequest(IPAContext &context,
		      [[maybe_unused]] const uint32_t frame,
		      [[maybe_unused]] IPAFrameContext &frameContext,
		      const ControlList &controls)
{
	if (!hasLens_)
		return;

	const auto &mode = controls.get(controls::AfMode);
	if (mode && *mode != mode_) {
		mode_ = *mode;
		if (mode_ == controls::AfModeContinuous) {
			startSearch();
		} else {
			phase_ = Phase::Idle;
			afState_ = controls::AfStateIdle;
			locked_ = false;
		}
	}

	const auto &trigger = controls.get(controls::AfTrigger);
	if (trigger && mode_ != controls::AfModeManual) {
		/* A search already in progress completes the trigger. */
		if (*trigger == controls::AfTriggerStart && phase_ != Phase::Search) {
			startSearch();
		} else if (*trigger == controls::AfTriggerCancel) {
			phase_ = Phase::Idle;
			afState_ = controls::AfStateIdle;
			locked_ = false;
		}
	}

	const auto &lensPosition = controls.get(controls::LensPosition);
	if (lensPosition && mode_ == controls::AfModeManual)
		moveTo(context, std::lround(dioptreToPosition_.eval(*lensPosition)));
}

/*
 * Place the lens on the peak of a Gaussian through the best position and its
 * nearest sampled neighbours on either side, the classic three point peak
 * interpolation of contrast autofocus. Without both neighbours, the best
 * position is used as is.
 */
int32_t Af::interpolatePeak() const
{
	auto best = scores_.find(bestPos_);
	if (best == scores_.end() || best == scores_.begin())
		return bestPos_;
	auto lower = std::prev(best);
	auto upper = std::next(best);
	if (upper == scores_.end() || lower->second <= 0.0 || upper->second <= 0.0)
		return bestPos_;

	/* A parabola through the logarithms, x relative to the best position. */
	double x0 = lower->first - bestPos_;
	double x2 = upper->first - bestPos_;
	double y0 = std::log(lower->second) - std::log(bestScore_);
	double y2 = std::log(upper->second) - std::log(bestScore_);

	/* y = a x^2 + b x through (x0, y0), (0, 0) and (x2, y2) */
	double a = (y0 / x0 - y2 / x2) / (x0 - x2);
	double b = y0 / x0 - a * x0;
	if (a >= 0.0)
		return bestPos_;

	double offset = std::clamp(-b / (2.0 * a), x0 / 2.0, x2 / 2.0);

	return bestPos_ + std::lround(offset);
}

void Af::finishSearch(IPAContext &context)
{
	double worst = lowestScore_;
	bool ok = worst > 0.0 && bestScore_ / worst >= kMinContrastRange;

	/* Sample the fine neighbours of the best coarse position first. */
	if (ok && !refining_) {
		refining_ = true;
		for (int32_t pos : { bestPos_ - step_, bestPos_ + step_ }) {
			if (pos >= scanMin_ && pos <= scanMax_ && !scores_.count(pos))
				refine_.push_back(pos);
		}
		if (!refine_.empty()) {
			moveTo(context, refine_.back());
			refine_.pop_back();
			return;
		}
	}

	int32_t target = ok ? interpolatePeak() : defaultPos_;

	afState_ = ok ? controls::AfStateFocused : controls::AfStateFailed;
	phase_ = Phase::Focused;
	locked_ = false;
	abortsLeft_ = kMaxAborts;
	focusedScore_ = 0.0;
	dropCount_ = 0;

	LOG(IPASoftIspAf, Debug)
		<< "Search done after " << scores_.size() << " positions: best "
		<< bestPos_ << " contrast " << bestScore_ << " (worst " << worst
		<< "), lens to " << target << (ok ? "" : ", no clear peak");

	moveTo(context, target);
}

void Af::record(double contrast)
{
	scores_[position_] = contrast;
	lowestScore_ = scores_.size() == 1 ? contrast
					   : std::min(lowestScore_, contrast);

	if (contrast > bestScore_) {
		bestScore_ = contrast;
		bestPos_ = position_;
		worseCount_ = 0;
	}
}

void Af::refineStep(IPAContext &context, double contrast)
{
	record(contrast);

	if (!refine_.empty()) {
		moveTo(context, refine_.back());
		refine_.pop_back();
		return;
	}

	finishSearch(context);
}

void Af::searchStep(IPAContext &context, double contrast)
{
	if (refining_) {
		refineStep(context, contrast);
		return;
	}

	record(contrast);

	bool peak = bestScore_ >= kPeakRatio * lowestScore_;
	if (peak && contrast < kWorseRatio * bestScore_)
		worseCount_++;

	/* Two positions past a clear peak: done. */
	if (worseCount_ >= 2) {
		finishSearch(context);
		return;
	}

	const int32_t coarse = 2 * step_;
	int32_t next = position_ + dir_ * coarse;
	bool atEnd = next < scanMin_ || next > scanMax_;

	/*
	 * Turn around when the first step away from the start clearly lowers
	 * the contrast, or when the end of the range is reached without having
	 * climbed to a peak.
	 */
	bool firstStepWorse = scores_.size() == 2 && bestPos_ == startPos_ &&
			      contrast < kFirstStepRatio * bestScore_;
	bool climbed = peak && bestPos_ != startPos_;

	if (!reversed_ && (firstStepWorse || (atEnd && !climbed))) {
		dir_ = -dir_;
		reversed_ = true;
		if (!firstStepWorse)
			worseCount_ = 0;
		next = startPos_ + dir_ * coarse;
		atEnd = next < scanMin_ || next > scanMax_;
	}

	if (atEnd) {
		finishSearch(context);
		return;
	}

	moveTo(context, next);
}

void Af::monitor(double contrast, double luma)
{
	/* The first statistics at the focused position set the reference. */
	if (focusedScore_ == 0.0) {
		focusedScore_ = contrast;
		focusedLuma_ = luma;
		return;
	}

	double ratio = contrast / focusedScore_;
	double lumaChange = std::abs(luma / focusedLuma_ - 1.0);
	if (ratio < dropRatio_ || ratio > 1.0 / dropRatio_ || lumaChange > 0.5)
		dropCount_++;
	else
		dropCount_ = 0;

	if (dropCount_ < dropFrames_)
		return;

	LOG(IPASoftIspAf, Debug)
		<< "Contrast changed from " << focusedScore_ << " to "
		<< contrast << ", waiting for a stable scene";

	wait(contrast);
}

void Af::wait(double contrast)
{
	locked_ = false;
	phase_ = Phase::Wait;
	afState_ = controls::AfStateScanning;
	waitCount_ = 0;
	lastScore_ = contrast;
	lastExposure_ = exposure_;
}

void Af::waitStable(IPAContext &context, double contrast)
{
	bool stable = std::abs(contrast / lastScore_ - 1.0) < kStableChange &&
		      std::abs(exposure_ / lastExposure_ - 1.0) < kStableExposureChange;
	lastScore_ = contrast;
	lastExposure_ = exposure_;

	if (!stable && ++waitCount_ < kMaxWait)
		return;

	/* These statistics are the first sample of the search. */
	startSearch();
	searchStep(context, contrast);
}

void Af::process(IPAContext &context,
		 [[maybe_unused]] const uint32_t frame,
		 IPAFrameContext &frameContext,
		 const SwIspStats *stats,
		 ControlList &metadata)
{
	if (!hasLens_)
		return;

	/* The AGC runs first and follows the lock from the previous frame. */
	utils::scope_exit publishLock{ [&] { context.activeState.af.locked = locked_; } };

	metadata.set(controls::AfState, afState_);
	metadata.set(controls::LensPosition,
		     static_cast<float>(positionToDioptre_.eval(position_)));

	if (!stats->valid || !stats->sharpnessLuma)
		return;

	double contrast = static_cast<double>(stats->sharpness) / stats->sharpnessLuma;
	double luma = static_cast<double>(stats->sharpnessLuma);
	exposure_ = frameContext.sensor.exposure * frameContext.sensor.gain;
	/* The search started at configure() has no exposure to refer to. */
	if (searchExposure_ == 0.0)
		searchExposure_ = exposure_;

	/* Phase detection measures every frame: contrast only as fallback */
	if (phaseUsable() || phase_ == Phase::PhaseMove)
		return;

	switch (phase_) {
	case Phase::Idle:
	case Phase::PhaseMove:
		return;

	case Phase::Focused:
		if (mode_ == controls::AfModeContinuous)
			monitor(contrast, luma);
		return;

	case Phase::Wait:
		waitStable(context, contrast);
		return;

	case Phase::Search:
		/* The first statistics after a move outside process() predate it. */
		if (skip_) {
			skip_ = false;
			return;
		}
		/* Contrast samples taken at different exposures do not compare. */
		if (abortsLeft_ && searchExposure_ > 0.0 &&
		    std::abs(exposure_ / searchExposure_ - 1.0) > kSearchExposureChange) {
			LOG(IPASoftIspAf, Debug)
				<< "Exposure changed during the search, waiting";
			abortsLeft_--;
			wait(contrast);
			return;
		}
		searchStep(context, contrast);
		return;
	}
}

/*
 * Phase detection is usable while its measurements come and were confident
 * enough lately; else the contrast search focuses.
 */
bool Af::phaseUsable() const
{
	return pdFrames_ > 0 && pdUnusable_ < kPhaseUnusableFrames;
}

void Af::startPhaseMove()
{
	locked_ = false;
	phase_ = Phase::PhaseMove;
	afState_ = controls::AfStateScanning;
	pdMoves_ = 0;
	pdSettle_ = 0;
}

/*
 * One measurement while following phase detection: in focus, or move the
 * lens by the disparity (its sign says the direction, its size the
 * distance, near focus about stepsPerPixel lens steps per pixel).
 */
bool Af::phaseStep(IPAContext &context, uint32_t frame, float shift,
		   float confidence)
{
	/*
	 * In dim light the confidence stays low even in focus: after a move
	 * the disparity it led to is enough, more moves only go back and forth.
	 */
	const double needed = pdMoves_ ? pd_.lowConfidence : pd_.minConfidence;
	if (confidence >= needed && std::abs(shift) <= pd_.focusedShift) {
		phase_ = Phase::Focused;
		afState_ = controls::AfStateFocused;
		pdOutside_ = 0;
		focusedScore_ = 0.0;
		dropCount_ = 0;
		LOG(IPASoftIspAf, Debug)
			<< "Phase detection: in focus at " << position_
			<< " after " << pdMoves_ << " moves";
		return false;
	}

	if (pdMoves_ >= pd_.maxMoves) {
		phase_ = Phase::Focused;
		afState_ = confidence >= pd_.minConfidence ? controls::AfStateFocused
							   : controls::AfStateFailed;
		pdOutside_ = 0;
		LOG(IPASoftIspAf, Debug)
			<< "Phase detection: stopped at " << position_
			<< ", disparity " << shift << " confidence " << confidence;
		return false;
	}

	/* the lens steps of the disparity: measured curve or proportional */
	double move = shiftToSteps_.empty() ? -shift * pd_.stepsPerPixel
					    : -shiftToSteps_.eval(shift);
	/*
	 * Less sure: only in its direction, at most a few contrast steps, and
	 * more the closer the confidence is to the one needed. A lens far from
	 * focus, as after a close-up, measures the right way with a low one.
	 */
	if (confidence < pd_.minConfidence) {
		double sure = std::clamp((confidence - pd_.lowConfidence) /
						 (pd_.minConfidence - pd_.lowConfidence),
					 0.0, 1.0);
		double limit = 3.0 * step_ * (1.0 + 4.0 * sure);
		move = std::clamp(move, -limit, limit);
	}

	int32_t target = std::clamp<int32_t>(position_ + std::lround(move),
					     scanMin_, scanMax_);
	if (target == position_) {
		phase_ = Phase::Focused;
		afState_ = controls::AfStateFocused;
		pdOutside_ = 0;
		return false;
	}

	LOG(IPASoftIspAf, Debug)
		<< "Phase detection: disparity " << shift << " confidence "
		<< confidence << ", lens " << position_ << " -> " << target;

	moveTo(context, target);
	pdMoves_++;
	pdSettle_ = pd_.settleFrames;
	pdMoveFrame_ = frame;

	return true;
}

bool Af::processPhase(IPAContext &context, uint32_t frame,
		      float shift, float confidence)
{
	if (!hasLens_)
		return false;

	pdFrames_++;
	if (confidence < pd_.lowConfidence)
		pdUnusable_ = std::min(pdUnusable_ + 1, kPhaseUnusableFrames);
	else
		pdUnusable_ = 0;

	if (mode_ == controls::AfModeManual)
		return false;

	/* the sensor's disparity at the sharpest position */
	shift -= pd_.shiftOffset;

	/*
	 * The next frame was already exposed when this one led to a move. It
	 * is not measured, unless its measurement crossed the move.
	 */
	if (pdMoves_ && frame - pdMoveFrame_ <= 1)
		return false;

	/* the lens is still moving */
	if (pdSettle_) {
		pdSettle_--;
		return false;
	}

	switch (phase_) {
	case Phase::Idle:
		return false;

	case Phase::Focused:
		if (mode_ != controls::AfModeContinuous)
			return false;
		if (confidence >= pd_.minConfidence &&
		    std::abs(shift) > pd_.refocusShift)
			pdOutside_++;
		else
			pdOutside_ = 0;
		if (pdOutside_ < pd_.refocusFrames)
			return false;
		startPhaseMove();
		break;

	case Phase::Wait:
	case Phase::Search:
		/* a refocus or a trigger: let phase detection do it */
		if (confidence < pd_.lowConfidence)
			return false;
		startPhaseMove();
		break;

	case Phase::PhaseMove:
		if (confidence < pd_.lowConfidence) {
			/* lost: the contrast search takes over */
			if (!phaseUsable())
				wait(0.0);
			return false;
		}
		break;
	}

	return phaseStep(context, frame, shift, confidence);
}

REGISTER_IPA_ALGORITHM(Af, "Af")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
