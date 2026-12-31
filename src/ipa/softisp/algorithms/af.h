/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast detection autofocus for the software ISP
 */

#pragma once

#include <map>
#include <optional>
#include <stdint.h>
#include <vector>

#include <libcamera/controls.h>

#include "libipa/pwl.h"

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class Af : public Algorithm
{
public:
	Af();
	~Af() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata) override;

	/*
	 * Phase detection measurement of a dual pixel sensor for a frame;
	 * returns true when it moved the lens.
	 */
	bool processPhase(IPAContext &context, uint32_t frame, float shift,
			  float confidence);

private:
	enum class Phase {
		Idle,
		Search,
		Focused,
		Wait,
		/* following the phase detection measurements */
		PhaseMove,
	};

	bool phaseUsable() const;
	void startPhaseMove();
	bool phaseStep(IPAContext &context, uint32_t frame, float shift,
		       float confidence);

	void startSearch();
	void searchStep(IPAContext &context, double contrast);
	void refineStep(IPAContext &context, double contrast);
	void record(double contrast);
	int32_t interpolatePeak() const;
	void finishSearch(IPAContext &context);
	void moveTo(IPAContext &context, int32_t position);
	void monitor(double contrast, double luma);
	void wait(double contrast);
	void waitStable(IPAContext &context, double contrast);

	/* Tuning */
	Pwl dioptreToPosition_;
	Pwl positionToDioptre_;
	int32_t scanMin_;
	int32_t scanMax_;
	int32_t defaultPos_;
	int32_t step_;
	double dropRatio_;
	unsigned int dropFrames_;

	/* Tuning: phase detection (dual pixel and phase detection pixels) */
	struct {
		/* lens steps per pixel of disparity, near focus */
		double stepsPerPixel;
		/* disparities of this confidence and more are followed */
		double minConfidence;
		/* below minConfidence: step in its direction from here */
		double lowConfidence;
		/* in focus below this disparity, in pixels */
		double focusedShift;
		/* refocus beyond this disparity, after refocusFrames frames */
		double refocusShift;
		unsigned int refocusFrames;
		/* frames skipped after a lens move: the lens settles */
		unsigned int settleFrames;
		/* lens moves at most per focus */
		unsigned int maxMoves;
		/* disparity at the sharpest lens position */
		double shiftOffset;
	} pd_;
	/* Tuning: lens steps to focus for a disparity, instead of stepsPerPixel */
	Pwl shiftToSteps_;

	/* Lens */
	bool hasLens_;
	int32_t lensMin_;
	int32_t lensMax_;

	/* State */
	int32_t mode_;
	Phase phase_;
	int32_t afState_;
	int32_t position_;
	int32_t startPos_;
	int32_t dir_;
	bool reversed_;
	std::map<int32_t, double> scores_;
	std::vector<int32_t> refine_;
	bool refining_;
	int32_t bestPos_;
	double bestScore_;
	double lowestScore_;
	unsigned int worseCount_;
	double focusedScore_;
	double focusedLuma_;
	double lastScore_;
	double exposure_;
	double searchExposure_;
	double lastExposure_;
	unsigned int abortsLeft_;
	unsigned int dropCount_;
	unsigned int waitCount_;
	bool locked_;
	bool skip_;

	/* Phase detection state */
	unsigned int pdFrames_;
	unsigned int pdUnusable_;
	unsigned int pdSettle_;
	unsigned int pdMoves_;
	uint32_t pdMoveFrame_;
	unsigned int pdOutside_;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
