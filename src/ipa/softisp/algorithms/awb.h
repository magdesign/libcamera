/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024-2025 Red Hat Inc.
 *
 * Auto white balance
 */

#pragma once

#include <optional>
#include <vector>

#include <libcamera/controls.h>

#include "libcamera/internal/software_isp/debayer_params.h"
#include "libcamera/internal/value_node.h"

#include "libipa/awb.h"
#include "libipa/fixedpoint.h"
#include "softisp/ipa_context.h"

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class SoftIspAwbStats;

class Awb : public Algorithm
{
public:
	Awb() = default;
	~Awb() = default;

	int init(IPAContext &context,
		 const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;

	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     DebayerParams *params) override;
	void process(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	SoftIspAwbStats calculateRgbMeans(IPAContext &context,
					  const SwIspStats *stats) const;
	std::optional<RGB<double>> greySearch(const IPAContext &context,
					      const SwIspStats *stats) const;
	double locusDistance(double &lr, double &lb, bool project) const;
	double locusMired(double lr, double lb) const;
	void locusAt(double mired, double &lr, double &lb) const;
	void keepWarmth(double &lr, double &lb) const;

	/* Grey surfaces under the colour gains curve: log(R/G), log(B/G). */
	struct LocusPoint {
		double lr;
		double lb;
		double mired;
	};
	std::vector<LocusPoint> locus_;
	double greyDistance_ = 0.0;
	double warmthReference_ = 0.0;
	double warmthKeep_ = 0.0;
	double greyMinWeight_ = 0.02;
	double greyBrightness_ = 1.0;
	double greyCentre_ = 0.0;
	double skinLr_ = 0.39;
	double skinLb_ = -0.37;
	double skinShare_ = 0.5;

	/*
	 * There actually is no Q register format for SoftISP, but allow the
	 * colour gains to range in the [0.0f, 3.999f] interval, which seems
	 * reasonable.
	 */
	AwbAlgorithm<UQ<2, 8>> awbAlgo_;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
