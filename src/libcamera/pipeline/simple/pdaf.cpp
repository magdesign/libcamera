/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Phase detection data of dual pixel sensors in the simple pipeline handler
 */

#include "pdaf.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <time.h>
#include <vector>

#include <linux/media.h>

#include <libcamera/base/log.h>

#include "libcamera/internal/bayer_format.h"
#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/media_object.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(SimplePipeline)

namespace pdaf {

namespace {

/* Buffers of phase detection data in flight */
constexpr unsigned int kNumBuffers = 4;

/* Phase detection lines averaged into one row: less noise */
constexpr unsigned int kRowGroup = 4;

/* Largest shift searched, in phase pixels */
constexpr int kMaxShift = 24;

/* Time the voice coil lens needs to settle after a move */
constexpr uint64_t kLensSettleNs = 30'000'000;

/* Frames older than this when they arrive are not measured */
constexpr uint64_t kMaxAgeNs = 100'000'000;

/* 10-bit value @a x of a line packed like RAW10 (CSI-2) */
inline unsigned int raw10(const uint8_t *line, unsigned int x)
{
	const uint8_t *p = line + x / 4 * 5;
	unsigned int i = x % 4;

	return (p[i] << 2) | ((p[4] >> (2 * i)) & 3);
}

/*
 * Rows of the window: groups of kRowGroup lines averaged, smoothed along x
 * and high-passed (a feature of about 12 pixels), for the left (even) or
 * right (odd) half pixels, between half pixel pairs xa and xb. @a lines
 * holds the copied lines, whose first value is half pixel pair x = v0 / 2.
 */
std::vector<float> prepare(const std::vector<uint8_t> &lines, unsigned int stride,
			   unsigned int v0, unsigned int rows, unsigned int width,
			   unsigned int xa, unsigned int xb, unsigned int parity)
{
	std::vector<float> avg(width);
	std::vector<float> smooth(width);
	std::vector<float> out(rows * width);

	for (unsigned int r = 0; r < rows; r++) {
		std::fill(avg.begin() + xa, avg.begin() + xb, 0.0f);
		for (unsigned int k = 0; k < kRowGroup; k++) {
			const uint8_t *line = lines.data() + (r * kRowGroup + k) * stride;
			for (unsigned int x = xa; x < xb; x++)
				avg[x] += raw10(line, 2 * x + parity - v0);
		}

		for (unsigned int x = xa; x < xb; x++) {
			unsigned int xl = x > xa ? x - 1 : xa;
			unsigned int xr = std::min(x + 1, xb - 1);
			smooth[x] = (avg[xl] + avg[x] + avg[xr]) / 3;
		}

		float *row = &out[r * width];
		for (unsigned int x = xa; x < xb; x++) {
			unsigned int xl = x >= xa + 6 ? x - 6 : xa;
			unsigned int xr = std::min(x + 6, xb - 1);
			row[x] = smooth[x] - (smooth[xl] + smooth[x] + smooth[xr]) / 3;
		}
	}

	return out;
}

} /* namespace */

Disparity measure(std::span<const uint8_t> data, unsigned int stride,
		  const Size &size, const Window &window)
{
	/* the left and right half pixels share each line */
	const unsigned int width = size.width / 2;
	const unsigned int x0 = std::clamp<int>(window.x * width, kMaxShift,
						width - kMaxShift - 1);
	const unsigned int x1 = std::clamp<int>((window.x + window.width) * width,
						x0 + 1, width - kMaxShift);
	const unsigned int y0 = std::clamp<unsigned int>(window.y * size.height, 0,
							 size.height - kRowGroup);
	const unsigned int lines = std::clamp<unsigned int>(window.height * size.height,
							    kRowGroup, size.height - y0);
	const unsigned int rows = lines / kRowGroup;

	if (data.size() < static_cast<size_t>(y0 + rows * kRowGroup) * stride)
		return { 0.0f, 0.0f };

	/*
	 * Copy the window once: the capture buffer is not cached, reading
	 * its values one by one is slow. Whole groups of 4 values (5 bytes).
	 */
	const unsigned int xa = x0 - kMaxShift;
	const unsigned int xb = x1 + kMaxShift;
	const unsigned int v0 = 2 * xa / 4 * 4;
	const unsigned int v1 = std::min((2 * xb + 3) / 4 * 4, size.width);
	const unsigned int b0 = v0 / 4 * 5;
	const unsigned int bytes = (v1 - v0) / 4 * 5;
	std::vector<uint8_t> copy(rows * kRowGroup * bytes);
	for (unsigned int l = 0; l < rows * kRowGroup; l++)
		std::memcpy(&copy[l * bytes], data.data() + (y0 + l) * stride + b0, bytes);

	std::vector<float> left = prepare(copy, bytes, v0, rows, width, xa, xb, 0);
	std::vector<float> right = prepare(copy, bytes, v0, rows, width, xa, xb, 1);

	const unsigned int n = x1 - x0;

	/* the left window, without its mean */
	double leftMean = 0;
	for (unsigned int r = 0; r < rows; r++)
		for (unsigned int x = x0; x < x1; x++)
			leftMean += left[r * width + x];
	leftMean /= rows * n;

	double leftEnergy = 0;
	for (unsigned int r = 0; r < rows; r++)
		for (unsigned int x = x0; x < x1; x++) {
			double l = left[r * width + x] - leftMean;
			leftEnergy += l * l;
		}

	std::array<double, 2 * kMaxShift + 1> corr{};
	for (int s = -kMaxShift; s <= kMaxShift; s++) {
		double mean = 0;
		for (unsigned int r = 0; r < rows; r++)
			for (unsigned int x = x0; x < x1; x++)
				mean += right[r * width + x + s];
		mean /= rows * n;

		double cross = 0, energy = 0;
		for (unsigned int r = 0; r < rows; r++)
			for (unsigned int x = x0; x < x1; x++) {
				double l = left[r * width + x] - leftMean;
				double v = right[r * width + x + s] - mean;
				cross += l * v;
				energy += v * v;
			}

		corr[s + kMaxShift] = leftEnergy > 0 && energy > 0
					      ? cross / std::sqrt(leftEnergy * energy)
					      : 0;
	}

	unsigned int best = std::max_element(corr.begin(), corr.end()) - corr.begin();
	float offset = 0;
	if (best > 0 && best < corr.size() - 1) {
		double den = corr[best - 1] - 2 * corr[best] + corr[best + 1];
		if (den != 0)
			offset = 0.5 * (corr[best - 1] - corr[best + 1]) / den;
	}

	return { static_cast<float>(best) - kMaxShift + offset,
		 static_cast<float>(std::max(0.0, corr[best])) };
}

} /* namespace pdaf */

std::unique_ptr<SimplePdaf>
SimplePdaf::create(MediaEntity *receiver, unsigned int pictureSource,
		   const Size &modeSize, const Size &size)
{
	if (modeSize.isNull() || size.isNull())
		return nullptr;

	/* CAMSS: the CSID's next source pad takes the sensor's next stream */
	if (receiver->name().rfind("msm_csid", 0) != 0)
		return nullptr;

	const MediaPad *pad = receiver->getPadByIndex(pictureSource + 1);
	if (!pad || !(pad->flags() & MEDIA_PAD_FL_SOURCE) || pad->links().empty())
		return nullptr;

	MediaLink *link = pad->links()[0];
	MediaEntity *output = link->sink()->entity();

	/* the output (a VFE RDI) and its video node */
	MediaEntity *videoEntity = nullptr;
	for (const MediaPad *p : output->pads()) {
		if (!(p->flags() & MEDIA_PAD_FL_SOURCE))
			continue;
		for (const MediaLink *l : p->links())
			if (l->sink()->entity()->function() == MEDIA_ENT_F_IO_V4L)
				videoEntity = l->sink()->entity();
	}
	if (!videoEntity)
		return nullptr;

	std::unique_ptr<SimplePdaf> pdaf(new SimplePdaf());
	pdaf->link_ = link;
	pdaf->receiverPad_ = pad->index();
	pdaf->modeSize_ = modeSize;
	pdaf->size_ = size;

	pdaf->receiver_ = std::make_unique<V4L2Subdevice>(receiver);
	pdaf->output_ = std::make_unique<V4L2Subdevice>(output);
	pdaf->video_ = std::make_unique<V4L2VideoDevice>(videoEntity);
	if (pdaf->receiver_->open() || pdaf->output_->open() || pdaf->video_->open()) {
		LOG(SimplePipeline, Warning)
			<< "Phase detection path through " << output->name()
			<< " not available";
		return nullptr;
	}

	LOG(SimplePipeline, Info)
		<< "Phase detection data " << size << " through "
		<< receiver->name() << " pad " << pad->index() << ", "
		<< output->name() << ", " << videoEntity->name();

	return pdaf;
}

SimplePdaf::~SimplePdaf()
{
	stop();
}

int SimplePdaf::configure(const Size &sensorSize, uint32_t code)
{
	int ret;

	active_ = false;

	if (sensorSize != modeSize_) {
		/* not in this mode: keep the CSID from enabling the stream */
		if (link_->flags() & MEDIA_LNK_FL_ENABLED)
			link_->setEnabled(false);
		return 0;
	}

	ret = link_->setEnabled(true);
	if (ret)
		return ret;

	V4L2SubdeviceFormat format{};
	format.code = code;
	format.size = size_;

	ret = receiver_->setFormat(receiverPad_, &format);
	if (ret)
		return ret;
	ret = output_->setFormat(0, &format);
	if (ret)
		return ret;

	/* the data is packed like RAW10 of the sensor's colour order */
	BayerFormat bayer = BayerFormat::fromMbusCode(code);
	bayer.packing = BayerFormat::Packing::CSI2;

	V4L2DeviceFormat videoFormat;
	videoFormat.fourcc = bayer.toV4L2PixelFormat();
	videoFormat.size = size_;
	ret = video_->setFormat(&videoFormat);
	if (ret)
		return ret;

	if (videoFormat.size != size_) {
		LOG(SimplePipeline, Error)
			<< "Phase detection capture in " << videoFormat;
		return -EINVAL;
	}

	stride_ = videoFormat.planes[0].bpl;
	active_ = true;

	return 0;
}

int SimplePdaf::start()
{
	if (!active_)
		return 0;

	int ret = video_->allocateBuffers(pdaf::kNumBuffers, &buffers_);
	if (ret < 0)
		return ret;

	video_->bufferReady.connect(this, &SimplePdaf::bufferReady);

	for (std::unique_ptr<FrameBuffer> &buffer : buffers_)
		video_->queueBuffer(buffer.get());

	ret = video_->streamOn();
	if (ret < 0) {
		stop();
		return ret;
	}

	return 0;
}

void SimplePdaf::stop()
{
	if (buffers_.empty())
		return;

	video_->streamOff();
	video_->bufferReady.disconnect(this, &SimplePdaf::bufferReady);
	video_->releaseBuffers();
	buffers_.clear();
}

void SimplePdaf::lensMoved()
{
	struct timespec now;
	clock_gettime(CLOCK_MONOTONIC, &now);
	settledAt_ = now.tv_sec * 1000000000ULL + now.tv_nsec + pdaf::kLensSettleNs;
}

void SimplePdaf::bufferReady(FrameBuffer *buffer)
{
	const FrameMetadata &metadata = buffer->metadata();

	/* streaming stops: the buffers come back without data */
	if (metadata.status == FrameMetadata::FrameCancelled)
		return;

	/*
	 * The timestamp is the start of the frame: one that started before
	 * the lens settled shows the old focus, or a mixture.
	 */
	struct timespec now;
	clock_gettime(CLOCK_MONOTONIC, &now);
	uint64_t nowNs = now.tv_sec * 1000000000ULL + now.tv_nsec;

	/*
	 * Measure only frames that are recent: when measuring falls behind,
	 * old frames would only delay the focus.
	 */
	if (metadata.status == FrameMetadata::FrameSuccess &&
	    metadata.timestamp >= settledAt_ &&
	    nowNs - metadata.timestamp < pdaf::kMaxAgeNs) {
		MappedFrameBuffer mapped(buffer, MappedFrameBuffer::MapFlag::Read);
		if (mapped.isValid()) {
			std::span<const uint8_t> data(mapped.planes()[0].data(),
						 mapped.planes()[0].size());
			pdaf::Disparity d = pdaf::measure(data, stride_, size_, window_);

			LOG(SimplePipeline, Debug)
				<< "Phase detection frame " << metadata.sequence
				<< ": disparity " << d.shift << " confidence "
				<< d.confidence;

			measured.emit(metadata.sequence, d);
		}
	}

	video_->queueBuffer(buffer);
}

} /* namespace libcamera */
