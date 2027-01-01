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
#include "libcamera/internal/dma_buf_allocator.h"
#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/media_object.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

#include "cached_buffers.h"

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

/*
 * Time the voice coil lens needs to settle after a move: a small step, plus
 * up to kLensTravelNs for a move across its whole range (the LC898217XC of
 * the OnePlus 6 still rings 30 ms after a jump of 900 of 1023 steps)
 */
constexpr uint64_t kLensSettleNs = 30'000'000;
constexpr uint64_t kLensTravelNs = 150'000'000;

/*
 * After this many measurements in a row that differ by less than
 * kSteadyShift, without a lens move, only one frame in kSteadyInterval is
 * measured. The first different one brings back the full rate.
 */
constexpr unsigned int kSteadyCount = 10;
constexpr float kSteadyShift = 1.0f;
constexpr unsigned int kSteadyInterval = 3;

/* Frames older than this when they arrive are not measured */
constexpr uint64_t kMaxAgeNs = 100'000'000;

/* Unpack @a groups groups of 4 values (5 bytes) packed like RAW10 (CSI-2) */
void unpackRaw10(const uint8_t *in, unsigned int groups, uint16_t *out)
{
	for (unsigned int i = 0; i < groups; i++, in += 5, out += 4) {
		unsigned int low = in[4];

		out[0] = (in[0] << 2) | (low & 3);
		out[1] = (in[1] << 2) | ((low >> 2) & 3);
		out[2] = (in[2] << 2) | ((low >> 4) & 3);
		out[3] = (in[3] << 2) | (low >> 6);
	}
}

/*
 * Smooth @a sum, the sum of kRowGroup lines, along x and high-pass it (a
 * feature of about 12 values) into @a out.
 */
void filterRow(const std::vector<unsigned int> &sum, std::vector<float> &smooth, float *out)
{
	/* wider than kMaxShift on both sides of the window, so than the edges */
	const unsigned int width = sum.size();
	const unsigned int *in = sum.data();
	float *mid = smooth.data();

	/* the edges apart: without them the loops become vector instructions */
	auto smoothAt = [&](unsigned int xl, unsigned int x, unsigned int xr) {
		mid[x] = static_cast<float>(in[xl] + in[x] + in[xr]) / 3;
	};
	smoothAt(0, 0, 1);
	for (unsigned int x = 1; x < width - 1; x++)
		smoothAt(x - 1, x, x + 1);
	smoothAt(width - 2, width - 1, width - 1);

	auto passAt = [&](unsigned int xl, unsigned int x, unsigned int xr) {
		out[x] = mid[x] - (mid[xl] + mid[x] + mid[xr]) / 3;
	};
	for (unsigned int x = 0; x < 6; x++)
		passAt(0, x, x + 6);
	for (unsigned int x = 6; x < width - 6; x++)
		passAt(x - 6, x, x + 6);
	for (unsigned int x = width - 6; x < width; x++)
		passAt(x - 6, x, width - 1);
}

/* Four floats at any address: SSE or NEON registers */
typedef float Float4 __attribute__((vector_size(16), aligned(4), may_alias));

/*
 * Sum of the products of @a n values. The compiler may not reorder a sum of
 * floats by itself, so the vectors are spelled out: this is by far the most
 * frequent operation of a measurement.
 */
float dot(const float *a, const float *b, unsigned int n)
{
	Float4 sum[4] = {};
	unsigned int i = 0;

	for (; i + 16 <= n; i += 16)
		for (unsigned int k = 0; k < 4; k++)
			sum[k] += *reinterpret_cast<const Float4 *>(a + i + 4 * k) *
				  *reinterpret_cast<const Float4 *>(b + i + 4 * k);

	Float4 total = sum[0] + sum[1] + sum[2] + sum[3];
	float result = total[0] + total[1] + total[2] + total[3];
	for (; i < n; i++)
		result += a[i] * b[i];

	return result;
}

} /* namespace */

Disparity measure(std::span<const uint8_t> data, unsigned int stride,
		  const Size &size, Layout layout, const Window &window)
{
	/*
	 * The left and right images: half the width of the data when their
	 * values alternate along each line, half the height when lines of
	 * them alternate.
	 */
	const bool rowPairs = layout == Layout::Rows;
	const unsigned int width = rowPairs ? size.width : size.width / 2;
	const unsigned int height = rowPairs ? size.height / 2 : size.height;
	const unsigned int x0 = std::clamp<int>(window.x * width, kMaxShift,
						width - kMaxShift - 1);
	const unsigned int x1 = std::clamp<int>((window.x + window.width) * width,
						x0 + 1, width - kMaxShift);
	const unsigned int y0 = std::clamp<unsigned int>(window.y * height, 0,
							 height - kRowGroup);
	const unsigned int lines = std::clamp<unsigned int>(window.height * height,
							    kRowGroup, height - y0);
	const unsigned int rows = lines / kRowGroup;

	/* Lines of the data in the window */
	const unsigned int dataLine0 = rowPairs ? 2 * y0 : y0;
	const unsigned int dataLines = (rowPairs ? 2 : 1) * rows * kRowGroup;
	if (data.size() < static_cast<size_t>(dataLine0 + dataLines) * stride)
		return { 0.0f, 0.0f };

	/*
	 * Copy the window once: the capture buffer is not cached, reading
	 * its values one by one is slow. Whole groups of 4 values (5 bytes).
	 */
	const unsigned int xa = x0 - kMaxShift;
	const unsigned int xb = x1 + kMaxShift;
	const unsigned int v0 = (rowPairs ? xa : 2 * xa) / 4 * 4;
	const unsigned int v1 = std::min(((rowPairs ? xb : 2 * xb) + 3) / 4 * 4,
					 size.width);
	const unsigned int b0 = v0 / 4 * 5;
	const unsigned int bytes = (v1 - v0) / 4 * 5;
	std::vector<uint8_t> copy(dataLines * bytes);
	for (unsigned int l = 0; l < dataLines; l++)
		std::memcpy(&copy[l * bytes],
			    data.data() + (dataLine0 + l) * stride + b0, bytes);

	/*
	 * Rows of the left and right image, from xa to xb: groups of
	 * kRowGroup lines added up and filtered.
	 */
	const unsigned int span = xb - xa;
	std::vector<uint16_t> line(v1 - v0);
	std::array<std::vector<unsigned int>, 2> sums{ std::vector<unsigned int>(span),
						       std::vector<unsigned int>(span) };
	std::vector<float> smooth(span);
	std::vector<float> left(rows * span);
	std::vector<float> right(rows * span);

	for (unsigned int r = 0; r < rows; r++) {
		std::fill(sums[0].begin(), sums[0].end(), 0);
		std::fill(sums[1].begin(), sums[1].end(), 0);

		const unsigned int groupLines = dataLines / rows;
		for (unsigned int k = 0; k < groupLines; k++) {
			unpackRaw10(&copy[(r * groupLines + k) * bytes], line.size() / 4,
				    line.data());

			if (rowPairs) {
				unsigned int *sum = sums[k % 2].data();
				const uint16_t *in = &line[xa - v0];
				for (unsigned int x = 0; x < span; x++)
					sum[x] += in[x];
			} else {
				unsigned int *sumLeft = sums[0].data();
				unsigned int *sumRight = sums[1].data();
				const uint16_t *in = &line[2 * xa - v0];
				for (unsigned int x = 0; x < span; x++) {
					sumLeft[x] += in[2 * x];
					sumRight[x] += in[2 * x + 1];
				}
			}
		}

		filterRow(sums[0], smooth, &left[r * span]);
		filterRow(sums[1], smooth, &right[r * span]);
	}

	/* the left window (x0 to x1), without its mean */
	const unsigned int n = x1 - x0;
	const double count = static_cast<double>(rows) * n;

	double leftMean = 0;
	for (unsigned int r = 0; r < rows; r++)
		for (unsigned int x = 0; x < n; x++)
			leftMean += left[r * span + kMaxShift + x];
	leftMean /= count;

	double leftEnergy = 0;
	for (unsigned int r = 0; r < rows; r++) {
		float *row = &left[r * span + kMaxShift];
		for (unsigned int x = 0; x < n; x++)
			row[x] -= leftMean;
		leftEnergy += dot(row, row, n);
	}

	/* sums of the columns of the right image, and of their squares */
	std::vector<double> columnSum(span);
	std::vector<double> columnSquares(span);
	for (unsigned int r = 0; r < rows; r++) {
		const float *row = &right[r * span];
		for (unsigned int x = 0; x < span; x++) {
			columnSum[x] += row[x];
			columnSquares[x] += static_cast<double>(row[x]) * row[x];
		}
	}

	/* the same of the right window, which moves by a column per shift */
	double rightSum = 0;
	double rightSquares = 0;
	for (unsigned int x = 0; x < n; x++) {
		rightSum += columnSum[x];
		rightSquares += columnSquares[x];
	}

	std::array<double, 2 * kMaxShift + 1> corr{};
	for (unsigned int s = 0; s < corr.size(); s++) {
		if (s > 0) {
			rightSum += columnSum[s + n - 1] - columnSum[s - 1];
			rightSquares += columnSquares[s + n - 1] - columnSquares[s - 1];
		}

		/* the left values have no mean, so that of the right ones cancels out */
		double cross = 0;
		for (unsigned int r = 0; r < rows; r++)
			cross += dot(&left[r * span + kMaxShift], &right[r * span + s], n);

		double energy = rightSquares - rightSum * rightSum / count;

		corr[s] = leftEnergy > 0 && energy > 0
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
		   const CameraSensorProperties::PhaseDetection &props)
{
	const Size &modeSize = props.modeSize;
	const Size &size = props.size;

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
	pdaf->layout_ = props.layout;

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
	release();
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

	int ret = exportCachedBuffers(video_.get(), pdaf::kNumBuffers, &buffers_);
	if (ret < 0)
		return ret;

	ret = video_->importBuffers(pdaf::kNumBuffers);
	if (ret < 0) {
		buffers_.clear();
		return ret;
	}

	video_->bufferReady.connect(this, &SimplePdaf::bufferReady);
	steady_ = 0;

	for (std::unique_ptr<FrameBuffer> &buffer : buffers_)
		video_->queueBuffer(buffer.get());

	ret = video_->streamOn();
	if (ret < 0) {
		stop();
		release();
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
}

void SimplePdaf::release()
{
	if (buffers_.empty())
		return;

	video_->releaseBuffers();
	buffers_.clear();
}

void SimplePdaf::lensMoved(float distance)
{
	struct timespec now;
	clock_gettime(CLOCK_MONOTONIC, &now);
	steady_ = 0;
	settledAt_ = now.tv_sec * 1000000000ULL + now.tv_nsec + pdaf::kLensSettleNs +
		     static_cast<uint64_t>(std::clamp(distance, 0.0f, 1.0f) * pdaf::kLensTravelNs);
}

void SimplePdaf::bufferReady(FrameBuffer *buffer)
{
	const FrameMetadata &metadata = buffer->metadata();

	/* streaming stops: the buffers come back without data */
	if (metadata.status == FrameMetadata::FrameCancelled)
		return;

	/*
	 * The timestamp is when the first line was read out, after its
	 * exposure. The window is read out later, by its place in the frame.
	 * When its exposure began before the lens settled, it shows the old
	 * focus, or a mixture.
	 */
	uint64_t exposed = metadata.timestamp;
	if (lineDurationNs && exposureLines) {
		exposed += static_cast<uint64_t>(modeSize_.height * window_.y) * lineDurationNs;
		exposed -= std::min(exposed, exposureLines(metadata.sequence) * lineDurationNs);
	}

	struct timespec now;
	clock_gettime(CLOCK_MONOTONIC, &now);
	uint64_t nowNs = now.tv_sec * 1000000000ULL + now.tv_nsec;

	/*
	 * Measure only frames that are recent: when measuring falls behind,
	 * old frames would only delay the focus.
	 */
	const bool due = steady_ < pdaf::kSteadyCount ||
			 metadata.sequence % pdaf::kSteadyInterval == 0;

	if (metadata.status == FrameMetadata::FrameSuccess && due &&
	    exposed >= settledAt_ &&
	    nowNs - metadata.timestamp < pdaf::kMaxAgeNs) {
		DmaSyncer sync(buffer->planes()[0].fd, DmaSyncer::SyncType::Read);
		MappedFrameBuffer mapped(buffer, MappedFrameBuffer::MapFlag::Read);
		if (mapped.isValid()) {
			std::span<const uint8_t> data(mapped.planes()[0].data(),
						 mapped.planes()[0].size());
			pdaf::Disparity d = pdaf::measure(data, stride_, size_, layout_, window_);

			LOG(SimplePipeline, Debug)
				<< "Phase detection frame " << metadata.sequence
				<< ": disparity " << d.shift << " confidence "
				<< d.confidence;

			if (std::abs(d.shift - lastShift_) < pdaf::kSteadyShift)
				steady_++;
			else
				steady_ = 0;
			lastShift_ = d.shift;

			measured.emit(metadata.sequence, d);
		}
	}

	video_->queueBuffer(buffer);
}

} /* namespace libcamera */
