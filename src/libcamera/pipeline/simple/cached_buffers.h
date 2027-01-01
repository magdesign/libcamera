/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Capture buffers in memory that is cached for the CPU
 */

#pragma once

#include <memory>
#include <vector>

#include <libcamera/framebuffer.h>

namespace libcamera {

class V4L2VideoDevice;

int exportCachedBuffers(V4L2VideoDevice *video, unsigned int count,
			std::vector<std::unique_ptr<FrameBuffer>> *buffers);
void syncForCpu(const FrameBuffer *buffer);

} /* namespace libcamera */
