/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Hardware image pipeline next to the raw capture in the simple pipeline
 * handler
 */

#include "hwisp.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

#include <linux/media-bus-format.h>
#include <linux/v4l2-controls.h>

#include <libcamera/base/log.h>

#include <libcamera/controls.h>
#include <libcamera/formats.h>

#include "libcamera/internal/media_device.h"
#include "libcamera/internal/media_object.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

#include "cached_buffers.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(SimplePipeline)

namespace {

/* Private controls of the CAMSS PIX line, see camss-vfe.h in the kernel */
constexpr uint32_t kCidBase = V4L2_CID_USER_BASE + 0x12f0;
constexpr uint32_t kCidBlackLevel = kCidBase + 0;
constexpr uint32_t kCidWbGains = kCidBase + 1;
constexpr uint32_t kCidColorMatrix = kCidBase + 2;
constexpr uint32_t kCidToneCurve = kCidBase + 3;
constexpr uint32_t kCidLensShading = kCidBase + 4;
constexpr uint32_t kCidNoiseFilter = kCidBase + 5;
constexpr uint32_t kCidDefectFilter = kCidBase + 6;

constexpr unsigned int kCurvePoints = 65;
constexpr unsigned int kCurveMax = 1023;
constexpr unsigned int kLscRows = 13;
constexpr unsigned int kLscColumns = 17;
constexpr unsigned int kNoiseLevels = 65;

/*
 * Noise the filter removes: photon noise, whose standard deviation grows
 * with the square root of the signal and of the gain. In units of the
 * filter, for a gain of 1 and a 64th of the full signal.
 */
constexpr float kPhotonNoise = 16.0f;

/*
 * From this gain on, pixels that stand out from their neighbors are corrected
 * as well: factors above and below them in 64ths, offsets for single pixels
 * and clusters, and a comparison with pixels of the same color only.
 */
constexpr float kDefectGain = 8.0f;
constexpr std::array<uint16_t, 5> kDefectFilter = { 64, 32, 128, 128, 1 };

/* Widths offered next to the full one, multiples of 16 as the chip needs */
constexpr std::array<unsigned int, 10> kWidths = {
	640, 800, 960, 1280, 1440, 1600, 1920, 2048, 2560, 3264,
};
constexpr unsigned int kMaxDownscale = 16;

Size outputSize(unsigned int width, const Size &input)
{
	const unsigned int height =
		std::lround(static_cast<double>(width) * input.height / input.width / 2) * 2;

	return { width, std::min(height, input.height & ~1U) };
}

/* The display value of a linear one, as the fragment shaders compute it */
float toneCurve(const DebayerParams &p, float x)
{
	x = std::clamp(x, 0.0f, 1.0f);
	x = x < 0.5f ? 0.5f * std::pow(x / 0.5f, p.contrastExp)
		     : 1.0f - 0.5f * std::pow((1.0f - x) / 0.5f, p.contrastExp);
	x = std::pow(x, p.gamma);
	x = std::clamp((x - p.toneBlack) / (p.toneWhite - p.toneBlack), 0.0f, 1.0f);
	x = std::pow(x, p.toneMid);
	return x + (x * x * (3.0f - 2.0f * x) - x) * p.toneContrast;
}

/*
 * The hardware draws straight lines between its points. Points on the curve
 * would make it too dark where the curve bends, most of all in the deep
 * shadows: place them for the least squared error between the points too.
 */
std::array<uint16_t, kCurvePoints> fitCurve(const DebayerParams &p)
{
	constexpr unsigned int kSamples = 16;
	std::array<double, kCurvePoints> diagonal{}, right{}, off{};

	for (unsigned int i = 0; i < kCurvePoints - 1; i++) {
		for (unsigned int s = 0; s < kSamples; s++) {
			const double t = (s + 0.5) / kSamples;
			const double y = toneCurve(p, (i + t) / (kCurvePoints - 1));

			diagonal[i] += (1 - t) * (1 - t);
			off[i] += (1 - t) * t;
			diagonal[i + 1] += t * t;
			right[i] += (1 - t) * y;
			right[i + 1] += t * y;
		}
	}

	/* Black stays black, white stays white */
	diagonal.front() = diagonal.back() = 1;
	right.front() = toneCurve(p, 0);
	right.back() = toneCurve(p, 1);
	right[1] -= off.front() * right.front();
	right[kCurvePoints - 2] -= off[kCurvePoints - 2] * right.back();

	/* Solve the tridiagonal system of the inner points */
	for (unsigned int i = 2; i < kCurvePoints - 1; i++) {
		const double f = off[i - 1] / diagonal[i - 1];
		diagonal[i] -= f * off[i - 1];
		right[i] -= f * right[i - 1];
	}
	for (unsigned int i = kCurvePoints - 2; i > 0; i--) {
		if (i < kCurvePoints - 2)
			right[i] -= off[i] * right[i + 1];
		right[i] /= diagonal[i];
	}

	std::array<uint16_t, kCurvePoints> curve;
	double last = 0;
	for (unsigned int i = 0; i < kCurvePoints; i++) {
		last = std::clamp(right[i], last, 1.0);
		curve[i] = std::lround(last * kCurveMax);
	}

	return curve;
}

/* Sample the gain table as a texture with linear filtering */
std::array<uint16_t, 3 * kLscRows * kLscColumns>
lensShading(const DebayerParams::LscLookupTable &lut)
{
	constexpr unsigned int kGrid = DebayerParams::kLscGridSize;
	std::array<uint16_t, 3 * kLscRows * kLscColumns> gains;

	auto position = [](unsigned int i, unsigned int count) {
		const float texel = static_cast<float>(i) / (count - 1) * kGrid - 0.5f;
		return std::clamp(texel, 0.0f, kGrid - 1.0f);
	};

	for (unsigned int row = 0; row < kLscRows; row++) {
		const float y = position(row, kLscRows);
		const unsigned int y0 = std::min<unsigned int>(y, kGrid - 2);

		for (unsigned int column = 0; column < kLscColumns; column++) {
			const float x = position(column, kLscColumns);
			const unsigned int x0 = std::min<unsigned int>(x, kGrid - 2);

			for (unsigned int c = 0; c < 3; c++) {
				auto texel = [&](unsigned int v, unsigned int u) -> float {
					return lut[(v * kGrid + u) *
						   DebayerParams::kLscValuesPerCell + c];
				};
				const float fx = x - x0, fy = y - y0;
				const float gain =
					(texel(y0, x0) * (1 - fx) + texel(y0, x0 + 1) * fx) * (1 - fy) +
					(texel(y0 + 1, x0) * (1 - fx) + texel(y0 + 1, x0 + 1) * fx) * fy;

				/* From 64 = 1 to 1024 = 1, at least 1 */
				gains[(c * kLscRows + row) * kLscColumns + column] =
					std::clamp<long>(std::lround(gain * 16), 1024, 8191);
			}
		}
	}

	return gains;
}

/* Inverse of the noise by brightness; then the part of the noise to keep */
std::array<uint16_t, kNoiseLevels + 1> noiseFilter(float gain)
{
	std::array<uint16_t, kNoiseLevels + 1> levels{};

	for (unsigned int i = 0; i < kNoiseLevels; i++) {
		const float noise = kPhotonNoise * std::sqrt(gain * std::max(i, 1U));
		levels[i] = std::clamp<long>(std::lround(8192 / noise), 1, 511);
	}

	return levels;
}

template<typename T, size_t N>
void setArray(ControlList &ctrls, uint32_t id, const std::array<T, N> &values)
{
	ctrls.set(id, ControlValue(std::span<const T>(values)));
}

} /* namespace */

std::unique_ptr<SimpleHwIsp>
SimpleHwIsp::create(MediaEntity *receiver, MediaEntity *rawOutput)
{
	if (receiver->name().rfind("msm_csid", 0) != 0)
		return nullptr;

	/* The PIX line of the VFE whose RDI takes the raw frames */
	const std::string name = rawOutput->name().substr(0, rawOutput->name().rfind('_')) + "_pix";

	MediaLink *link = nullptr;
	for (const MediaPad *pad : receiver->pads()) {
		if (!(pad->flags() & MEDIA_PAD_FL_SOURCE))
			continue;
		/* The CSID's last output is the one for the image pipeline */
		for (MediaLink *l : pad->links())
			if (l->sink()->entity()->name() == name)
				link = l;
	}
	if (!link)
		return nullptr;

	MediaEntity *isp = link->sink()->entity();
	MediaEntity *videoEntity = nullptr;
	for (const MediaPad *pad : isp->pads()) {
		if (!(pad->flags() & MEDIA_PAD_FL_SOURCE))
			continue;
		for (const MediaLink *l : pad->links())
			if (l->sink()->entity()->function() == MEDIA_ENT_F_IO_V4L)
				videoEntity = l->sink()->entity();
	}
	if (!videoEntity)
		return nullptr;

	std::unique_ptr<SimpleHwIsp> hwIsp(new SimpleHwIsp());
	hwIsp->link_ = link;
	hwIsp->receiverPad_ = link->source()->index();
	hwIsp->receiver_ = std::make_unique<V4L2Subdevice>(receiver);
	hwIsp->isp_ = std::make_unique<V4L2Subdevice>(isp);
	hwIsp->video_ = std::make_unique<V4L2VideoDevice>(videoEntity);
	if (hwIsp->receiver_->open() || hwIsp->isp_->open() || hwIsp->video_->open())
		return nullptr;

	/* Kernels without support for the pipeline have the line, but no controls */
	const ControlInfoMap &controls = hwIsp->isp_->controls();
	for (uint32_t id : { kCidBlackLevel, kCidWbGains, kCidColorMatrix,
			     kCidToneCurve, kCidLensShading, kCidNoiseFilter,
			     kCidDefectFilter }) {
		if (controls.find(id) == controls.end())
			return nullptr;
	}

	hwIsp->video_->bufferReady.connect(hwIsp.get(), [p = hwIsp.get()](FrameBuffer *buffer) {
		p->bufferReady.emit(buffer);
	});

	LOG(SimplePipeline, Debug)
		<< "Hardware image pipeline through " << receiver->name()
		<< " pad " << hwIsp->receiverPad_ << ", " << name << ", "
		<< videoEntity->name();

	return hwIsp;
}

SimpleHwIsp::~SimpleHwIsp()
{
	stop();
}

PixelFormat SimpleHwIsp::format()
{
	return formats::NV12;
}

std::vector<Size> SimpleHwIsp::sizes(const Size &input)
{
	std::vector<Size> sizes;

	if (input.isNull() || input.width % 16)
		return sizes;

	for (unsigned int width : kWidths)
		if (width < input.width && width * kMaxDownscale >= input.width)
			sizes.push_back(outputSize(width, input));
	sizes.push_back(outputSize(input.width, input));

	return sizes;
}

Size SimpleHwIsp::adjust(const Size &requested, const Size &input)
{
	const unsigned int step = 16;

	/* An output size stays as it is, whatever its rounding */
	if (!(requested.width % step) && requested.width <= input.width &&
	    requested.width * kMaxDownscale >= input.width &&
	    requested == outputSize(requested.width, input))
		return requested;

	unsigned int width = std::max<unsigned int>(
		requested.width,
		std::ceil(static_cast<double>(requested.height) * input.width / input.height));

	width = (width + step - 1) / step * step;
	width = std::clamp(width, (input.width / kMaxDownscale + step) / step * step, input.width);

	return outputSize(width, input);
}

std::tuple<unsigned int, unsigned int>
SimpleHwIsp::strideAndFrameSize(const Size &size)
{
	V4L2DeviceFormat format;
	format.fourcc = video_->toV4L2PixelFormat(SimpleHwIsp::format());
	format.size = size;

	if (video_->tryFormat(&format) || format.size != size)
		return { 0, 0 };

	return { format.planes[0].bpl, format.planes[0].size };
}

int SimpleHwIsp::configure(const Size &input, uint32_t code, const Size &output)
{
	params_.reset();

	int ret = link_->setEnabled(true);
	if (ret)
		return ret;

	V4L2SubdeviceFormat format{};
	format.code = code;
	format.size = input;
	ret = receiver_->setFormat(receiverPad_, &format);
	if (ret)
		return ret;
	ret = isp_->setFormat(0, &format);
	if (ret)
		return ret;
	if (format.size != input || format.code != code) {
		LOG(SimplePipeline, Error)
			<< "Hardware image pipeline takes " << format
			<< " instead of " << input;
		return -EINVAL;
	}

	format.code = MEDIA_BUS_FMT_YUYV8_1_5X8;
	format.size = output;
	ret = isp_->setFormat(1, &format);
	if (ret)
		return ret;

	V4L2DeviceFormat videoFormat;
	videoFormat.fourcc = video_->toV4L2PixelFormat(SimpleHwIsp::format());
	videoFormat.size = output;
	ret = video_->setFormat(&videoFormat);
	if (ret)
		return ret;

	if (format.size != output || videoFormat.size != output) {
		LOG(SimplePipeline, Error)
			<< "Hardware image pipeline gives " << videoFormat
			<< " instead of " << output;
		return -EINVAL;
	}

	return 0;
}

void SimpleHwIsp::disable()
{
	if (link_->flags() & MEDIA_LNK_FL_ENABLED)
		link_->setEnabled(false);
}

int SimpleHwIsp::exportBuffers(unsigned int count,
			       std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	return exportCachedBuffers(video_.get(), count, buffers);
}

int SimpleHwIsp::start(unsigned int bufferCount)
{
	int ret = video_->importBuffers(bufferCount);
	if (ret < 0)
		return ret;

	running_ = true;

	ret = video_->streamOn();
	if (ret < 0)
		stop();

	return ret;
}

void SimpleHwIsp::stop()
{
	if (!running_)
		return;

	running_ = false;
	video_->streamOff();
	video_->releaseBuffers();
}

int SimpleHwIsp::queueBuffer(FrameBuffer *buffer)
{
	return video_->queueBuffer(buffer);
}

void SimpleHwIsp::setParams(const DebayerParams &params)
{
	const DebayerParams *old = params_ ? &*params_ : nullptr;
	ControlList ctrls(isp_->controls());

	if (!old || old->blackLevel != params.blackLevel)
		ctrls.set(kCidBlackLevel,
			  static_cast<int32_t>(std::lround(std::clamp(params.blackLevel.g(), 0.0, 0.25) * 16383)));

	if (!old || old->gains != params.gains) {
		std::array<uint32_t, 3> gains;
		for (unsigned int i = 0; i < 3; i++)
			gains[i] = std::clamp<long>(std::lround(params.gains[i] * 128), 0, 4095);
		setArray(ctrls, kCidWbGains, gains);
	}

	std::array<int32_t, 9> matrix;
	bool matrixChanged = !old;
	for (unsigned int i = 0; i < 9; i++) {
		const float value = params.combinedMatrix[i / 3][i % 3];

		matrix[i] = std::clamp<long>(std::lround(value * 512), -2048, 2047);
		matrixChanged |= old && old->combinedMatrix[i / 3][i % 3] != value;
	}
	if (matrixChanged)
		setArray(ctrls, kCidColorMatrix, matrix);

	if (!old || old->gamma != params.gamma ||
	    old->contrastExp != params.contrastExp ||
	    old->toneBlack != params.toneBlack ||
	    old->toneWhite != params.toneWhite ||
	    old->toneMid != params.toneMid ||
	    old->toneContrast != params.toneContrast)
		setArray(ctrls, kCidToneCurve, fitCurve(params));

	if (!old || old->lscLut != params.lscLut)
		setArray(ctrls, kCidLensShading, lensShading(params.lscLut));

	/* Less than a tenth more or less gain makes no visible difference */
	float gain = std::max(params.sensorGain, 1.0f);
	const bool gainChanged = !old || std::abs(gain / old->sensorGain - 1) > 0.1f;
	if (gainChanged) {
		setArray(ctrls, kCidNoiseFilter, noiseFilter(gain));
		setArray(ctrls, kCidDefectFilter,
			 gain >= kDefectGain ? kDefectFilter : std::array<uint16_t, 5>{});
	} else {
		gain = old->sensorGain;
	}

	if (!ctrls.empty() && isp_->setControls(&ctrls)) {
		LOG(SimplePipeline, Warning)
			<< "Failed to set up the hardware image pipeline";
		params_.reset();
		return;
	}

	params_ = params;
	params_->sensorGain = gain;
}

} /* namespace libcamera */
