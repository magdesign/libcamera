/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023, Linaro Ltd
 *
 * Statistics data format used by the software ISP and software IPA
 */

#pragma once

#include <array>
#include <stdint.h>

#include "libcamera/internal/vector.h"

namespace libcamera {

/**
 * \brief Statistics for the Software ISP
 *
 * The software ISP computes two types of statistics:
 *
 * - The accumulator counts the number of non-saturated pixels and sums their
 *   R, G and B channels individually. Pixels that have any saturated channel
 *   are skipped as they don't provide accurate colour information due to
 *   clipping.
 *
 * - The histogram groups pixels in bins based on their luminance and counts
 *   the number of pixels in each bin. Saturated pixels are included.
 *
 * The value types are large enough to not overflow. Should they still overflow
 * for some reason, no check is performed and they wrap around.
 */
struct SwIspStats {
	/**
	 * \brief True if the statistics buffer contains valid data, false if
	 *        no statistics were generated for this frame
	 */
	bool valid;
	/**
	 * \brief Sums of colour channels of all the unsaturated pixels
	 */
	RGB<uint64_t> sum_;
	/**
	 * \brief Number of unsaturated pixels accumulated in \a sum_
	 */
	uint64_t numPixels_;
	/**
	 * \brief Number of bins in the yHistogram
	 */
	static constexpr unsigned int kYHistogramSize = 256;
	/**
	 * \brief Type of the histogram.
	 */
	using Histogram = std::array<uint32_t, kYHistogramSize>;
	/**
	 * \brief A histogram of luminance values of all the sampled pixels
	 */
	Histogram yHistogram;
	/**
	 * \brief Number of AWB zones across the window
	 */
	static constexpr unsigned int kAwbZonesX = 16;
	/**
	 * \brief Number of AWB zones down the window
	 */
	static constexpr unsigned int kAwbZonesY = 12;
	/**
	 * \brief Colour sums of the unsaturated pixels in one AWB zone
	 */
	struct AwbZone {
		/** \brief Sum of the red values */
		uint32_t r;
		/** \brief Sum of the green values */
		uint32_t g;
		/** \brief Sum of the blue values */
		uint32_t b;
		/** \brief Number of pixels summed */
		uint32_t count;
	};
	/**
	 * \brief Colour sums per zone, row by row, scaled like \a sum_
	 *
	 * The window is divided into kAwbZonesX by kAwbZonesY zones, so that
	 * white balance can tell grey surfaces from coloured ones.
	 */
	std::array<AwbZone, kAwbZonesX * kAwbZonesY> awbZones;
	/**
	 * \brief Sum of the absolute horizontal second derivatives of the
	 * luminance over the centre half of the window, at a spacing of one and
	 * of two samples
	 *
	 * This is a contrast measure for autofocus. Divide it by
	 * \a sharpnessLuma to make it independent of the exposure.
	 */
	uint64_t sharpness;
	/**
	 * \brief Sum of the luminance samples used for \a sharpness
	 */
	uint64_t sharpnessLuma;
};

/**
 * \brief Statistics buffers shared between the software ISP and the IPA
 *
 * The IPA reads the statistics of a frame asynchronously, while the ISP
 * already gathers those of the next frames: each frame with statistics gets
 * its own buffer, in turn, and the frames without statistics a buffer that
 * stays invalid. The bufferId of SwStatsCpu::statsReady indexes this array.
 */
struct SwIspStatsBuffers {
	/** \brief Buffers in turn for frames with statistics */
	static constexpr unsigned int kNumValid = 4;
	/** \brief Index of the buffer of frames without statistics */
	static constexpr unsigned int kInvalid = kNumValid;

	std::array<SwIspStats, kNumValid + 1> buffers;
};

} /* namespace libcamera */
