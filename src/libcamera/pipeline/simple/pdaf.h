/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Phase detection data of dual pixel sensors in the simple pipeline handler
 */

#pragma once

#include <functional>
#include <memory>
#include <span>
#include <stdint.h>
#include <vector>

#include <libcamera/base/signal.h>

#include <libcamera/framebuffer.h>
#include <libcamera/geometry.h>

#include "libcamera/internal/camera_sensor_properties.h"

namespace libcamera {

class MediaEntity;
class MediaLink;
class V4L2Subdevice;
class V4L2VideoDevice;

namespace pdaf {

/* Disparity between the left and right half pixel images of a window */
struct Disparity {
	/* Shift of the right image relative to the left one, in phase pixels */
	float shift;
	/* Peak of the normalised cross correlation, 0..1 */
	float confidence;
};

/*
 * Window of the phase detection image, as fractions of its width and
 * height.
 */
struct Window {
	float x, y, width, height;
};

using Layout = CameraSensorProperties::PhaseDetection::Layout;

/*
 * Measure the disparity in one window of a phase detection buffer: lines
 * of 10-bit values packed like RAW10 (CSI-2), left and right values
 * alternating along each line or line by line (@a layout).
 */
Disparity measure(std::span<const uint8_t> data, unsigned int stride,
		  const Size &size, Layout layout, const Window &window);

} /* namespace pdaf */

/*
 * Capture of the phase detection stream of a sensor, through a second
 * output of the CSI-2 receiver, next to the picture. Today: Qualcomm CAMSS,
 * whose CSID gives source pad n the n-th stream of the sensor's frame
 * descriptor, with the phase detection stream as the sensor's second.
 */
class SimplePdaf
{
public:
	/*
	 * Find the phase detection path next to the picture path that goes
	 * from @a receiver source pad @a pictureSource, for a sensor whose
	 * phase detection stream has @a size in the sensor mode @a modeSize.
	 */
	static std::unique_ptr<SimplePdaf>
	create(MediaEntity *receiver, unsigned int pictureSource,
	       const CameraSensorProperties::PhaseDetection &props);

	~SimplePdaf();

	/*
	 * Set up the path for a sensor mode of @a sensorSize and media bus
	 * @a code. The path stays off (active() false) in other modes.
	 */
	int configure(const Size &sensorSize, uint32_t code);
	bool active() const { return active_; }

	int start();
	void stop();
	/* Free the buffers, when no stream of the device runs any more */
	void release();

	/*
	 * The lens was moved by @a distance, as a fraction of its range (1
	 * when unknown): frames exposed before it settled show the old focus
	 * and are not measured.
	 */
	void lensMoved(float distance);

	/*
	 * Exposure of a frame, in lines, and the time a line takes: with them
	 * frames are used as soon as their exposure began after the lens
	 * settled.
	 */
	std::function<uint32_t(uint32_t sequence)> exposureLines;
	uint64_t lineDurationNs = 0;

	/* Disparity of the window, with the sequence number of the frame */
	Signal<uint32_t, const pdaf::Disparity &> measured;

	pdaf::Window window_{ 1.0f / 3, 1.0f / 3, 1.0f / 3, 1.0f / 3 };

private:
	SimplePdaf() = default;

	void bufferReady(FrameBuffer *buffer);

	MediaLink *link_ = nullptr;
	std::unique_ptr<V4L2Subdevice> receiver_;
	unsigned int receiverPad_ = 0;
	std::unique_ptr<V4L2Subdevice> output_;
	std::unique_ptr<V4L2VideoDevice> video_;
	Size modeSize_;
	Size size_;
	pdaf::Layout layout_ = pdaf::Layout::Columns;
	unsigned int stride_ = 0;
	bool active_ = false;
	/* CLOCK_MONOTONIC time, in ns, after which frames show the lens settled */
	uint64_t settledAt_ = 0;
	/* Measurements in a row that showed the same, and the last one */
	unsigned int steady_ = 0;
	float lastShift_ = 0.0f;
	std::vector<std::unique_ptr<FrameBuffer>> buffers_;
};

} /* namespace libcamera */
