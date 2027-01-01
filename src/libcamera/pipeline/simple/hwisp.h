/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Hardware image pipeline next to the raw capture in the simple pipeline
 * handler
 */

#pragma once

#include <memory>
#include <optional>
#include <stdint.h>
#include <tuple>
#include <vector>

#include <libcamera/base/signal.h>

#include <libcamera/framebuffer.h>
#include <libcamera/geometry.h>
#include <libcamera/pixel_format.h>

#include "libcamera/internal/software_isp/debayer_params.h"

namespace libcamera {

class MediaEntity;
class MediaLink;
class V4L2Subdevice;
class V4L2VideoDevice;

/*
 * Pictures processed and scaled by the image pipeline of the capture
 * hardware, from the same sensor frames that are captured raw. The
 * parameters are those the software ISP gives to its shaders. Today:
 * Qualcomm CAMSS with the PIX line of a Titan 170 VFE.
 */
class SimpleHwIsp
{
public:
	/*
	 * Find the image pipeline next to the raw path that leaves
	 * @a receiver for the VFE output @a rawOutput.
	 */
	static std::unique_ptr<SimpleHwIsp>
	create(MediaEntity *receiver, MediaEntity *rawOutput);

	~SimpleHwIsp();

	static PixelFormat format();
	/*
	 * Output sizes for a sensor image, null if it is too big. The image is
	 * scaled, and cropped around its center for other aspect ratios.
	 */
	static SizeRange sizes(const Size &input);

	std::tuple<unsigned int, unsigned int>
	strideAndFrameSize(const Size &size);

	int configure(const Size &input, uint32_t code, const Size &output);
	/* Take the path out of the pipeline, for captures without it */
	void disable();

	int exportBuffers(unsigned int count,
			  std::vector<std::unique_ptr<FrameBuffer>> *buffers);
	int start(unsigned int bufferCount);
	void stop();
	/* Free the buffers, when no stream of the device runs any more */
	void release();
	int queueBuffer(FrameBuffer *buffer);

	void setParams(const DebayerParams &params);

	Signal<FrameBuffer *> bufferReady;

private:
	SimpleHwIsp() = default;

	MediaLink *link_ = nullptr;
	std::unique_ptr<V4L2Subdevice> receiver_;
	unsigned int receiverPad_ = 0;
	std::unique_ptr<V4L2Subdevice> isp_;
	std::unique_ptr<V4L2VideoDevice> video_;
	bool running_ = false;
	/* Parameters last written, none after a change of the configuration */
	std::optional<DebayerParams> params_;
};

} /* namespace libcamera */
