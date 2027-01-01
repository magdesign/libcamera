/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023, Linaro Ltd
 * Copyright (C) 2023, Red Hat Inc.
 *
 * Authors:
 * Hans de Goede <hdegoede@redhat.com>
 *
 * CPU based software statistics implementation
 */

#pragma once

#include <algorithm>
#include <stdint.h>
#include <vector>

#include <libcamera/base/signal.h>

#include <libcamera/framebuffer.h>
#include <libcamera/geometry.h>

#include "libcamera/internal/bayer_format.h"
#include "libcamera/internal/shared_mem_object.h"
#include "libcamera/internal/software_isp/swisp_stats.h"

#include "benchmark.h"

namespace libcamera {

class CameraManager;
class MappedFrameBuffer;
class PixelFormat;
struct StreamConfiguration;

class SwStatsCpu
{
public:
	SwStatsCpu(const CameraManager &cm, bool quadBayer = false);
	~SwStatsCpu() = default;

	/*
	 * The combination of pipeline + sensor delays means that
	 * exposure changes can take up to 3 frames to get applied,
	 * Run stats once every 4 frames to ensure any previous
	 * exposure changes have been applied.
	 */
	static constexpr uint32_t kStatPerNumFrames = 4;

	bool isValid() const { return sharedStats_.fd().isValid(); }

	const SharedFD &getStatsFD() { return sharedStats_.fd(); }

	const Size &patternSize() { return patternSize_; }

	int configure(const StreamConfiguration &inputCfg, unsigned int statsBufferCount = 1);
	void setWindow(const Rectangle &window);
	void startFrame(uint32_t frame);
	void finishFrame(uint32_t frame, uint32_t bufferId);
	void skipFrame(uint32_t frame);
	void processFrame(uint32_t frame, uint32_t bufferId, MappedFrameBuffer &input);

	void processLine0(uint32_t frame, unsigned int y, const uint8_t *src[], unsigned int statsBufferIndex = 0)
	{
		if (frame % kStatPerNumFrames)
			return;

		if ((y & ySkipMask_) || y < static_cast<unsigned int>(window_.y) ||
		    y >= (window_.y + window_.height))
			return;

		setAfRow(y - window_.y);
		(this->*stats0_)(src, stats_[statsBufferIndex]);
	}

	void processLine2(uint32_t frame, unsigned int y, const uint8_t *src[], unsigned int statsBufferIndex = 0)
	{
		if (frame % kStatPerNumFrames)
			return;

		if ((y & ySkipMask_) || y < static_cast<unsigned int>(window_.y) ||
		    y >= (window_.y + window_.height))
			return;

		setAfRow(y - window_.y);
		(this->*stats2_)(src, stats_[statsBufferIndex]);
	}

	Signal<uint32_t, uint32_t> statsReady;

private:
	using statsProcessFn = void (SwStatsCpu::*)(const uint8_t *src[], SwIspStats &stats);
	using processFrameFn = void (SwStatsCpu::*)(MappedFrameBuffer &in);

	int setupStandardBayerOrder(BayerFormat::Order order);
	/* Bayer 8 bpp unpacked */
	void statsBGGR8Line0(const uint8_t *src[], SwIspStats &stats);
	/* Bayer 10 bpp unpacked */
	void statsBGGR10Line0(const uint8_t *src[], SwIspStats &stats);
	/* Bayer 12 bpp unpacked */
	void statsBGGR12Line0(const uint8_t *src[], SwIspStats &stats);
	/* Bayer 10 bpp packed */
	void statsBGGR10PLine0(const uint8_t *src[], SwIspStats &stats);
	void statsGBRG10PLine0(const uint8_t *src[], SwIspStats &stats);
	void statsQuadRGGB10P(const uint8_t *src[], SwIspStats &stats);
	/* Bayer 12 bpp packed */
	void statsBGGR12PLine0(const uint8_t *src[], SwIspStats &stats);
	void statsGBRG12PLine0(const uint8_t *src[], SwIspStats &stats);

	void processBayerFrame2(MappedFrameBuffer &in);
	void processQuadBayerFrame(MappedFrameBuffer &in);

	processFrameFn processFrame_;

	/* Variables set by configure(), used every line */
	statsProcessFn stats0_;
	statsProcessFn stats2_;
	bool swapLines_;

	unsigned int ySkipMask_;
	/* Lines copied from the capture buffer for processBayerFrame2() */
	std::vector<uint8_t> lineCopy_;

	Rectangle window_;

	/*
	 * Autofocus sharpness is measured over the centre half of the window:
	 * rows window_.height / 4 to 3 * window_.height / 4, and the matching
	 * range of samples along each line.
	 */
	void setAfRow(unsigned int y)
	{
		afRow_ = y >= window_.height / 4 && y < window_.height * 3 / 4;
		awbZoneBase_ = std::min(y * SwIspStats::kAwbZonesY / std::max(window_.height, 1u),
					SwIspStats::kAwbZonesY - 1) *
			       SwIspStats::kAwbZonesX;
	}
	bool afRow_ = false;
	/* First AWB zone of the current row, and samples to zones (Q16). */
	unsigned int awbZoneBase_ = 0;
	unsigned int awbZoneXMul_ = 0;
	unsigned int afSampleStart_ = 0;
	unsigned int afSampleEnd_ = 0;

	Size patternSize_;

	unsigned int xShift_;
	unsigned int stride_;
	unsigned int sumShift_;
	bool quadBayer_;
	BayerFormat::Order quadBayerOrder_ = BayerFormat::RGGB;

	std::vector<SwIspStats> stats_;
	SharedMemObject<SwIspStatsBuffers> sharedStats_;
	/* Next buffer of sharedStats_ for a frame with statistics */
	unsigned int nextBuffer_ = 0;
	Benchmark bench_;
};

} /* namespace libcamera */
