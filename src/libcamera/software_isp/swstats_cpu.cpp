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

#include "libcamera/internal/software_isp/swstats_cpu.h"

#include <cstring>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/stream.h>

#include "libcamera/internal/bayer_format.h"
#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/software_isp/quad_bayer.h"

namespace libcamera {

/**
 * \class SwStatsCpu
 * \brief Class for gathering statistics on the CPU
 *
 * CPU based software ISP statistics implementation.
 *
 * This class offers a configure function + functions to gather statistics on a
 * line by line basis. This allows CPU based software debayering to interleave
 * debayering and statistics gathering on a line by line basis while the input
 * data is still hot in the cache.
 *
 * It is also possible to specify a window over which to gather statistics
 * instead of processing the whole frame.
 */

/**
 * \fn SwStatsCpu::SwStatsCpu(const CameraManager &cm)
 * \brief Construct a SwStatsCpu object
 * \param[in] cm The camera manager
 *
 * Creates a SwStatsCpu object and initialises shared memory for statistics
 * exchange.
 */

/**
 * \fn bool SwStatsCpu::isValid() const
 * \brief Gets whether the statistics object is valid
 *
 * \return True if it's valid, false otherwise
 */

/**
 * \fn const SharedFD &SwStatsCpu::getStatsFD()
 * \brief Get the file descriptor for the statistics
 *
 * \return The file descriptor
 */

/**
 * \fn const Size &SwStatsCpu::patternSize()
 * \brief Get the pattern size
 *
 * For some input-formats, e.g. Bayer data, processing is done multiple lines
 * and/or columns at a time. Get width and height at which the (bayer) pattern
 * repeats. Window values are rounded down to a multiple of this and the height
 * also indicates if processLine2() should be called or not.
 * This may only be called after a successful configure() call.
 *
 * Valid sizes are: 1x1, 2x2, 4x2 or 4x4.
 *
 * \return The pattern size
 */

/**
 * \fn void SwStatsCpu::processLine0(uint32_t frame, unsigned int y, const uint8_t *src[], unsigned int statsBufferIndex = 0)
 * \brief Process line 0
 * \param[in] frame The frame number
 * \param[in] y The y coordinate
 * \param[in] src The input data
 * \param[in] statsBufferIndex Index of stats buffer to use for multi-threading
 *
 * This function processes line 0 for input formats with
 * patternSize height == 1.
 * It'll process line 0 and 1 for input formats with patternSize height >= 2.
 * This function may only be called after a successful setWindow() call.
 *
 * This function takes an array of src pointers each pointing to a line in
 * the source image.
 *
 * Bayer input data requires (patternSize_.height + 1) src pointers, with
 * the middle element of the array pointing to the actual line being processed.
 * Earlier element(s) will point to the previous line(s) and later element(s)
 * to the next line(s). See the DebayerCpu::debayerFn documentation for details.
 *
 * Planar input data requires a src pointer for each plane, with src[0] pointing
 * to the line in plane 0, etc.
 *
 * For non Bayer single plane input data only a single src pointer is required.
 *
 * The statsBufferIndex value must be less than the statsBufferCount value passed
 * to configure().
 */

/**
 * \fn void SwStatsCpu::processLine2(uint32_t frame, unsigned int y, const uint8_t *src[], unsigned int statsBufferIndex = 0)
 * \brief Process line 2 and 3
 * \param[in] frame The frame number
 * \param[in] y The y coordinate
 * \param[in] src The input data
 * \param[in] statsBufferIndex Index of stats buffer to use for multi-threading
 *
 * This function processes line 2 and 3 for input formats with
 * patternSize height == 4.
 * This function may only be called after a successful setWindow() call.
 */

/**
 * \var Signal<> SwStatsCpu::statsReady
 * \brief Signals that the statistics are ready
 */

/**
 * \var SwStatsCpu::kStatPerNumFrames
 * \brief Run stats once every kStatPerNumFrames frames
 */

/**
 * \typedef SwStatsCpu::statsProcessFn
 * \brief Called when there is data to get statistics from
 * \param[in] src The input data
 *
 * These functions take an array of (patternSize_.height + 1) src
 * pointers each pointing to a line in the source image. The middle
 * element of the array will point to the actual line being processed.
 * Earlier element(s) will point to the previous line(s) and later
 * element(s) to the next line(s).
 *
 * See the documentation of DebayerCpu::debayerFn for more details.
 */

/**
 * \var unsigned int SwStatsCpu::ySkipMask_
 * \brief Skip lines where this bitmask is set in y
 */

/**
 * \var Rectangle SwStatsCpu::window_
 * \brief Statistics window, set by setWindow(), used every line
 */

/**
 * \var unsigned int SwStatsCpu::xShift_
 * \brief The offset of x, applied to window_.x for bayer variants
 *
 * This can either be 0 or 1.
 */

LOG_DEFINE_CATEGORY(SwStatsCpu)

SwStatsCpu::SwStatsCpu(const CameraManager &cm, bool quadBayer)
	: quadBayer_(quadBayer), sharedStats_("softIsp_stats"), bench_(cm, "CPU stats")
{
	if (!sharedStats_)
		LOG(SwStatsCpu, Error)
			<< "Failed to create shared memory for statistics";
}

/*
 * Hardcode the AWB stats saturation threshold to 95% of the maximum value.
 *
 * \todo Investigate if this should be made dynamic, based on sensor
 * (non-)linearity and noise level.
 */
static constexpr unsigned int kSaturationThreshold = 0.95 * 256;

static constexpr unsigned int kRedYMul = 77; /* 0.299 * 256 */
static constexpr unsigned int kGreenYMul = 150; /* 0.587 * 256 */
static constexpr unsigned int kBlueYMul = 29; /* 0.114 * 256 */

#define SWSTATS_START_LINE_STATS(pixel_t) \
	pixel_t r, g, g2, b;              \
	uint64_t yVal;                    \
                                          \
	uint64_t sumR = 0;                \
	uint64_t sumG = 0;                \
	uint64_t sumB = 0;                \
	uint64_t nSamples = 0;            \
                                          \
	uint64_t yPrev1 = 0, yPrev2 = 0;  \
	uint64_t yPrev3 = 0, yPrev4 = 0;  \
	unsigned int sample = 0;          \
	uint64_t sharpness = 0;           \
	uint64_t sharpnessLuma = 0;

#define SWSTATS_ACCUMULATE_LINE_STATS(div)      \
	if (r < kSaturationThreshold * (div) && \
	    g < kSaturationThreshold * (div) && \
	    b < kSaturationThreshold * (div)) { \
		sumR += r;                      \
		sumG += g;                      \
		sumB += b;                      \
		nSamples++;                     \
		SwIspStats::AwbZone &zone =     \
			stats.awbZones[awbZoneBase_ + \
				       std::min((sample * awbZoneXMul_) >> 16, \
						SwIspStats::kAwbZonesX - 1)]; \
		zone.r += r;                    \
		zone.g += g;                    \
		zone.b += b;                    \
		zone.count++;                   \
	}                                       \
                                                \
	yVal = r * kRedYMul;                    \
	yVal += g * kGreenYMul;                 \
	yVal += b * kBlueYMul;                  \
	stats.yHistogram[yVal * SwIspStats::kYHistogramSize / (256 * 256 * (div))]++; \
                                                \
	if (afRow_ && sample >= afSampleStart_ && sample < afSampleEnd_) { \
		if (sample >= afSampleStart_ + 4) {   \
			sharpness += utils::abs_diff(yVal + yPrev2, 2 * yPrev1); \
			sharpness += utils::abs_diff(yVal + yPrev4, 2 * yPrev2); \
		}                               \
		sharpnessLuma += yVal;          \
	}                                       \
	yPrev4 = yPrev3;                        \
	yPrev3 = yPrev2;                        \
	yPrev2 = yPrev1;                        \
	yPrev1 = yVal;                          \
	sample++;

#define SWSTATS_FINISH_LINE_STATS()        \
	stats.sum_.r() += sumR;            \
	stats.sum_.g() += sumG;            \
	stats.sum_.b() += sumB;            \
	stats.numPixels_ += nSamples;      \
	stats.sharpness += sharpness;      \
	stats.sharpnessLuma += sharpnessLuma;

void SwStatsCpu::statsBGGR8Line0(const uint8_t *src[], SwIspStats &stats)
{
	const uint8_t *src0 = src[1] + window_.x;
	const uint8_t *src1 = src[2] + window_.x;

	SWSTATS_START_LINE_STATS(uint8_t)

	if (swapLines_)
		std::swap(src0, src1);

	/* x += 4 sample every other 2x2 block */
	for (unsigned int x = 0; x < window_.width; x += 4) {
		b = src0[x];
		g = src0[x + 1];
		g2 = src1[x];
		r = src1[x + 1];

		g = (g + g2) / 2;

		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsBGGR10Line0(const uint8_t *src[], SwIspStats &stats)
{
	const uint16_t *src0 = (const uint16_t *)src[1] + window_.x;
	const uint16_t *src1 = (const uint16_t *)src[2] + window_.x;

	SWSTATS_START_LINE_STATS(uint16_t)

	if (swapLines_)
		std::swap(src0, src1);

	/* x += 4 sample every other 2x2 block */
	for (unsigned int x = 0; x < window_.width; x += 4) {
		b = src0[x];
		g = src0[x + 1];
		g2 = src1[x];
		r = src1[x + 1];

		g = (g + g2) / 2;

		/* divide Y by 4 for 10 -> 8 bpp value */
		SWSTATS_ACCUMULATE_LINE_STATS(4)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsBGGR12Line0(const uint8_t *src[], SwIspStats &stats)
{
	const uint16_t *src0 = (const uint16_t *)src[1] + window_.x;
	const uint16_t *src1 = (const uint16_t *)src[2] + window_.x;

	SWSTATS_START_LINE_STATS(uint16_t)

	if (swapLines_)
		std::swap(src0, src1);

	/* x += 4 sample every other 2x2 block */
	for (unsigned int x = 0; x < window_.width; x += 4) {
		b = src0[x];
		g = src0[x + 1];
		g2 = src1[x];
		r = src1[x + 1];

		g = (g + g2) / 2;

		/* divide Y by 16 for 12 -> 8 bpp value */
		SWSTATS_ACCUMULATE_LINE_STATS(16)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsBGGR10PLine0(const uint8_t *src[], SwIspStats &stats)
{
	const uint8_t *src0 = src[1] + window_.x * 5 / 4;
	const uint8_t *src1 = src[2] + window_.x * 5 / 4;
	const unsigned int widthInBytes = window_.width * 5 / 4;

	if (swapLines_)
		std::swap(src0, src1);

	SWSTATS_START_LINE_STATS(uint8_t)

	/* x += 5 sample every other 2x2 block */
	for (unsigned int x = 0; x < widthInBytes; x += 5) {
		/* BGGR */
		b = src0[x];
		g = src0[x + 1];
		g2 = src1[x];
		r = src1[x + 1];
		g = (g + g2) / 2;
		/* Data is already 8 bits, divide by 1 */
		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsGBRG10PLine0(const uint8_t *src[], SwIspStats &stats)
{
	const uint8_t *src0 = src[1] + window_.x * 5 / 4;
	const uint8_t *src1 = src[2] + window_.x * 5 / 4;
	const unsigned int widthInBytes = window_.width * 5 / 4;

	if (swapLines_)
		std::swap(src0, src1);

	SWSTATS_START_LINE_STATS(uint8_t)

	/* x += 5 sample every other 2x2 block */
	for (unsigned int x = 0; x < widthInBytes; x += 5) {
		/* GBRG */
		g = src0[x];
		b = src0[x + 1];
		r = src1[x];
		g2 = src1[x + 1];
		g = (g + g2) / 2;
		/* Data is already 8 bits, divide by 1 */
		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsQuadRGGB10P(const uint8_t *src[], SwIspStats &stats)
{
	const unsigned int widthInBytes = window_.width * 5 / 4;

	SWSTATS_START_LINE_STATS(uint8_t)
	(void)g2;

	/* One logical RGGB tile occupies a 4x4 physical quad-cell block. */
	for (unsigned int x = 0; x + 4 < widthInBytes; x += 10) {
		auto rgb = normalizeQuadBayerTile(
			[&](unsigned int cellX, unsigned int cellY) {
				const unsigned int row = cellY * 2;
				const unsigned int column = x + cellX * 2;
				return static_cast<uint8_t>(
					(src[row][column] + src[row][column + 1] +
					 src[row + 1][column] + src[row + 1][column + 1]) /
					4);
			},
			quadBayerOrder_);
		r = rgb[0];
		g = rgb[1];
		b = rgb[2];
		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsBGGR12PLine0(const uint8_t *src[], SwIspStats &stats)
{
	const uint8_t *src0 = src[1] + window_.x * 3 / 2;
	const uint8_t *src1 = src[2] + window_.x * 3 / 2;
	const unsigned int widthInBytes = window_.width * 3 / 2;

	SWSTATS_START_LINE_STATS(uint8_t)

	if (swapLines_)
		std::swap(src0, src1);

	/* x += 6 sample every other 2x2 block */
	for (unsigned int x = 0; x < widthInBytes; x += 6) {
		b = src0[x];
		g = src0[x + 1];
		g2 = src1[x];
		r = src1[x + 1];

		g = (g + g2) / 2;

		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsGBRG12PLine0(const uint8_t *src[], SwIspStats &stats)
{
	const uint8_t *src0 = src[1] + window_.x * 3 / 2;
	const uint8_t *src1 = src[2] + window_.x * 3 / 2;
	const unsigned int widthInBytes = window_.width * 3 / 2;

	SWSTATS_START_LINE_STATS(uint8_t)

	if (swapLines_)
		std::swap(src0, src1);

	/* x += 6 sample every other 2x2 block */
	for (unsigned int x = 0; x < widthInBytes; x += 6) {
		g = src0[x];
		b = src0[x + 1];
		r = src1[x];
		g2 = src1[x + 1];

		g = (g + g2) / 2;

		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	SWSTATS_FINISH_LINE_STATS()
}

/**
 * \brief Reset state to start statistics gathering for a new frame
 * \param[in] frame The frame number
 *
 * This may only be called after a successful setWindow() call.
 */
void SwStatsCpu::startFrame(uint32_t frame)
{
	if (frame % kStatPerNumFrames)
		return;

	if (window_.width == 0)
		LOG(SwStatsCpu, Error) << "Calling startFrame() without setWindow()";

	for (auto &s : stats_) {
		s.sum_ = RGB<uint64_t>({ 0, 0, 0 });
		s.numPixels_ = 0;
		s.yHistogram.fill(0);
		s.awbZones.fill({});
		s.sharpness = 0;
		s.sharpnessLuma = 0;
	}
}

/**
 * \brief Finish statistics calculation for the current frame
 * \param[in] frame The frame number
 * \param[in] bufferId ID of the statistics buffer
 *
 * This may only be called after a successful setWindow() call.
 */
void SwStatsCpu::finishFrame(uint32_t frame, [[maybe_unused]] uint32_t bufferId)
{
	bool valid = frame % kStatPerNumFrames == 0;

	/*
	 * The IPA may still read the statistics of earlier frames: write each
	 * frame's to a buffer of its own, and tell the IPA which one.
	 */
	unsigned int index = SwIspStatsBuffers::kInvalid;
	if (valid) {
		index = nextBuffer_;
		nextBuffer_ = (nextBuffer_ + 1) % SwIspStatsBuffers::kNumValid;
	}

	SwIspStats &shared = sharedStats_->buffers[index];

	if (valid) {
		shared.sum_ = RGB<uint64_t>({ 0, 0, 0 });
		shared.numPixels_ = 0;
		shared.yHistogram.fill(0);
		shared.awbZones.fill({});
		shared.sharpness = 0;
		shared.sharpnessLuma = 0;
		for (const auto &s : stats_) {
			shared.sum_ += s.sum_;
			shared.numPixels_ += s.numPixels_;
			shared.sharpness += s.sharpness;
			shared.sharpnessLuma += s.sharpnessLuma;
			for (unsigned int j = 0; j < SwIspStats::kYHistogramSize; j++)
				shared.yHistogram[j] += s.yHistogram[j];
			for (unsigned int j = 0; j < s.awbZones.size(); j++) {
				shared.awbZones[j].r += s.awbZones[j].r;
				shared.awbZones[j].g += s.awbZones[j].g;
				shared.awbZones[j].b += s.awbZones[j].b;
				shared.awbZones[j].count += s.awbZones[j].count;
			}
		}

		shared.sum_ >>= sumShift_;
		for (auto &zone : shared.awbZones) {
			zone.r >>= sumShift_;
			zone.g >>= sumShift_;
			zone.b >>= sumShift_;
		}
	}

	shared.valid = valid;
	statsReady.emit(frame, index);
}

/**
 * \brief Setup SwStatsCpu object for standard Bayer orders
 * \param[in] order The Bayer order
 *
 * Check if order is a standard Bayer order and setup xShift_ and swapLines_
 * so that a single BGGR stats function can be used for all 4 standard orders.
 */
int SwStatsCpu::setupStandardBayerOrder(BayerFormat::Order order)
{
	switch (order) {
	case BayerFormat::BGGR:
		xShift_ = 0;
		swapLines_ = false;
		break;
	case BayerFormat::GBRG:
		xShift_ = 1; /* BGGR -> GBRG */
		swapLines_ = false;
		break;
	case BayerFormat::GRBG:
		xShift_ = 0;
		swapLines_ = true; /* BGGR -> GRBG */
		break;
	case BayerFormat::RGGB:
		xShift_ = 1; /* BGGR -> GBRG */
		swapLines_ = true; /* GBRG -> RGGB */
		break;
	default:
		return -EINVAL;
	}

	patternSize_.height = 2;
	patternSize_.width = 2;
	ySkipMask_ = 0x02; /* Skip every 3th and 4th line */
	return 0;
}

/**
 * \brief Configure the statistics object for the passed in input format
 * \param[in] inputCfg The input format
 * \param[in] statsBufferCount number of internal stats buffers to use for multi-threading
 *
 * \return 0 on success, a negative errno value on failure
 */
int SwStatsCpu::configure(const StreamConfiguration &inputCfg, unsigned int statsBufferCount)
{
	stride_ = inputCfg.stride;
	stats_.resize(statsBufferCount);

	BayerFormat bayerFormat =
		BayerFormat::fromPixelFormat(inputCfg.pixelFormat);

	if (quadBayer_) {
		if (!isQuadBayerInputFormatSupported(inputCfg.pixelFormat) ||
		    !isQuadBayerInputSizeSupported(inputCfg.size))
			return -EINVAL;
		quadBayerOrder_ = bayerFormat.order;
		patternSize_ = { 4, 4 };
		xShift_ = 0;
		sumShift_ = 0;
		processFrame_ = &SwStatsCpu::processQuadBayerFrame;
		return 0;
	}

	if (bayerFormat.packing == BayerFormat::Packing::None &&
	    setupStandardBayerOrder(bayerFormat.order) == 0) {
		processFrame_ = &SwStatsCpu::processBayerFrame2;
		switch (bayerFormat.bitDepth) {
		case 8:
			stats0_ = &SwStatsCpu::statsBGGR8Line0;
			sumShift_ = 0;
			return 0;
		case 10:
			stats0_ = &SwStatsCpu::statsBGGR10Line0;
			sumShift_ = 2;
			return 0;
		case 12:
			stats0_ = &SwStatsCpu::statsBGGR12Line0;
			sumShift_ = 4;
			return 0;
		}
	}

	uint8_t bitDepth = bayerFormat.bitDepth;

	if ((bitDepth == 10 || bitDepth == 12) &&
	    bayerFormat.packing == BayerFormat::Packing::CSI2) {
		if (bitDepth == 10)
			patternSize_.width = 4; /* 5 bytes per *4* pixels */
		else
			patternSize_.width = 2; /* 3 bytes for *2* pixels */

		patternSize_.height = 2;

		/* Skip every 3th and 4th line, sample every other 2x2 block */
		ySkipMask_ = 0x02;
		/*
		 * Big frames take one line pair in eight, 190000 samples at
		 * 12 MP: the statistics then stay within a frame time.
		 */
		if (inputCfg.size.width * inputCfg.size.height > 8000000)
			ySkipMask_ = 0x0e;
		xShift_ = 0;
		sumShift_ = 0;
		processFrame_ = &SwStatsCpu::processBayerFrame2;

		switch (bayerFormat.order) {
		case BayerFormat::BGGR:
		case BayerFormat::GRBG:
			stats0_ = (bitDepth == 10) ? &SwStatsCpu::statsBGGR10PLine0 : &SwStatsCpu::statsBGGR12PLine0;
			swapLines_ = bayerFormat.order == BayerFormat::GRBG;
			return 0;
		case BayerFormat::GBRG:
		case BayerFormat::RGGB:
			stats0_ = (bitDepth == 10) ? &SwStatsCpu::statsGBRG10PLine0 : &SwStatsCpu::statsGBRG12PLine0;
			swapLines_ = bayerFormat.order == BayerFormat::RGGB;
			return 0;
		default:
			break;
		}
	}

	LOG(SwStatsCpu, Info)
		<< "Unsupported input format " << inputCfg.pixelFormat.toString();
	return -EINVAL;
}

/**
 * \brief Specify window coordinates over which to gather statistics
 * \param[in] window The window object.
 *
 * This method specifies the image area over which to gather the statistics.
 * It must be called to set the area, otherwise the default zero-sized
 * \a Rectangle is used and no statistics is gathered.
 *
 * The specified \a window is relative to what is passed to the processLine*
 * methods. For example, if statistics are to be gathered from the entire
 * processed area, then \a window should be a rectangle with the top-left corner
 * of (0,0) and the same size as the processed area. If only a part of the
 * processed area (e.g. its centre) is to be considered for statistics, then
 * \a window should specify such a restriction accordingly.
 *
 * It is the responsibility of the callers to provide sensible \a window values,
 * most notably not exceeding the original image boundaries. This means, among
 * other, that neither coordinate of the top-left corner shall be negative.
 *
 * Due to limitations of the implementation, the method may adjust the window
 * slightly if it is not aligned according to the bayer pattern determined in
 * \a SwStatsCpu::configure(). In that case the window will be modified such that
 * the sides are no larger than the original, and that the new bottom-left
 * corner will be no further from (0,0) (along either axis) than the original
 * was.
 */
void SwStatsCpu::setWindow(const Rectangle &window)
{
	ASSERT(window.x >= 0 && window.y >= 0);

	window_ = window;

	window_.x &= ~(patternSize_.width - 1);
	window_.x += xShift_;
	window_.y &= ~(patternSize_.height - 1);

	/* width_ - xShift_ to make sure the window fits */
	window_.width = (window_.width > xShift_ ? window_.width - xShift_ : 0);
	window_.width &= ~(patternSize_.width - 1);
	window_.height &= ~(patternSize_.height - 1);

	/*
	 * The line statistics take one sample per 4 pixels (every other 2x2
	 * block); use the centre half of them for the autofocus sharpness.
	 */
	unsigned int samples = window_.width / 4;
	afSampleStart_ = samples / 4;
	afSampleEnd_ = samples * 3 / 4;
	awbZoneXMul_ = samples ? (SwIspStats::kAwbZonesX << 16) / samples : 0;
}

void SwStatsCpu::processBayerFrame2(MappedFrameBuffer &in)
{
	const uint8_t *src = in.planes()[0].data();
	const uint8_t *linePointers[3];

	/* Adjust src for starting at window_.y */
	src += window_.y * stride_;

	/*
	 * The capture buffer is not cached: reading it value by value costs a
	 * bus access each, about 300 ms for 12 MP. Copy each line pair once,
	 * with wide reads, and gather the statistics from the copy.
	 */
	lineCopy_.resize(2 * stride_);

	for (unsigned int y = 0; y < window_.height; y += 2) {
		if (y & ySkipMask_) {
			src += stride_ * 2;
			continue;
		}

		std::memcpy(lineCopy_.data(), src, 2 * stride_);

		/* linePointers[0] is not used by any stats0_ functions */
		linePointers[1] = lineCopy_.data();
		linePointers[2] = lineCopy_.data() + stride_;
		setAfRow(y);
		(this->*stats0_)(linePointers, stats_[0]);
		src += stride_ * 2;
	}
}

void SwStatsCpu::processQuadBayerFrame(MappedFrameBuffer &in)
{
	const uint8_t *src = in.planes()[0].data() + window_.y * stride_;
	const uint8_t *rows[4];

	/* As processBayerFrame2(): read the uncached buffer in wide copies */
	lineCopy_.resize(4 * stride_);

	for (unsigned int y = 0; y + 3 < window_.height; y += 8) {
		std::memcpy(lineCopy_.data(), src, 4 * stride_);
		for (unsigned int row = 0; row < 4; ++row)
			rows[row] = lineCopy_.data() + row * stride_ + window_.x * 5 / 4;
		setAfRow(y);
		statsQuadRGGB10P(rows, stats_[0]);
		src += stride_ * 8;
	}
}

/**
 * \brief Report a frame without statistics
 * \param[in] frame The frame number
 */
void SwStatsCpu::skipFrame(uint32_t frame)
{
	sharedStats_->buffers[SwIspStatsBuffers::kInvalid].valid = false;
	statsReady.emit(frame, SwIspStatsBuffers::kInvalid);
}

/**
 * \brief Calculate statistics for a frame in one go
 * \param[in] frame The frame number
 * \param[in] bufferId ID of the statistics buffer
 * \param[in] input The frame to process
 *
 * This may only be called after a successful setWindow() call.
 */
void SwStatsCpu::processFrame(uint32_t frame, uint32_t bufferId, MappedFrameBuffer &input)
{
	if (frame % kStatPerNumFrames) {
		finishFrame(frame, bufferId);
		return;
	}

	bench_.startFrame();
	startFrame(frame);
	(this->*processFrame_)(input);
	finishFrame(frame, bufferId);
	bench_.finishFrame();
}

} /* namespace libcamera */
