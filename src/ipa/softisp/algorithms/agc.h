/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Red Hat Inc.
 *
 * Exposure and gain
 */

#pragma once

#include <optional>
#include <utility>

#include <libipa/agc.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class Agc : public Algorithm
{
public:
	int init(IPAContext &context, const ValueNode &tuningData) override;

	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;

	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext, const ControlList &controls) override;

	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, DebayerParams *params) override;

	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	bool applied(const IPAFrameContext &frameContext);

	AgcAlgorithm agc_;

	/* Exposure and gain last requested from the sensor */
	std::optional<std::pair<uint32_t, double>> requested_;
	/* Statistics skipped in a row because they predate requested_ */
	unsigned int waited_ = 0;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
