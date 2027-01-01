/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Capture buffers in memory that is cached for the CPU
 *
 * Drivers that use vb2-dma-contig without a coherent device hand out buffers
 * that are not cached for the CPU, where reading a 12 megapixel frame takes
 * tens of milliseconds. Buffers of a dma-buf allocator are cached, and need
 * their cache invalidated before the CPU reads a new frame.
 */

#include "cached_buffers.h"

#include <algorithm>

#include <libcamera/base/log.h>

#include "libcamera/internal/dma_buf_allocator.h"
#include "libcamera/internal/formats.h"
#include "libcamera/internal/v4l2_videodevice.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(SimplePipeline)

/*
 * Allocate buffers for the format configured on @a video, which has to import
 * them. Falls back to the buffers of the driver.
 */
int exportCachedBuffers(V4L2VideoDevice *video, unsigned int count,
			std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	V4L2DeviceFormat format;
	int ret = video->getFormat(&format);
	if (ret)
		return ret;

	/* The planes share one buffer: only formats with one V4L2 plane */
	if (format.planesCount == 1) {
		const PixelFormatInfo &info = PixelFormatInfo::info(format.fourcc);
		std::vector<unsigned int> planeSizes{ format.planes[0].size };

		if (info.isValid() && info.numPlanes() > 1) {
			unsigned int left = format.planes[0].size;

			planeSizes.clear();
			for (unsigned int i = 0; i < info.numPlanes(); i++) {
				const unsigned int stride = format.planes[0].bpl *
							    info.planes[i].bytesPerGroup /
							    info.planes[0].bytesPerGroup;
				const unsigned int size =
					std::min(info.planeSize(format.size.height, i, stride),
						 left);
				planeSizes.push_back(size);
				left -= size;
			}
			/* What the driver wants beyond the image */
			planeSizes.back() += left;
		}

		DmaBufAllocator allocator(DmaBufAllocator::DmaBufAllocatorFlag::SystemHeap |
					  DmaBufAllocator::DmaBufAllocatorFlag::UDmaBuf);
		if (allocator.isValid()) {
			ret = allocator.exportBuffers(count, planeSizes, buffers);
			if (ret > 0)
				return ret;
		}
	}

	LOG(SimplePipeline, Info)
		<< "Using the buffers of the driver, slow to read for the CPU";

	return video->exportBuffers(count, buffers);
}

/* Drop what the CPU has cached of a buffer that the hardware just filled */
void syncForCpu(const FrameBuffer *buffer)
{
	const SharedFD *last = nullptr;

	for (const FrameBuffer::Plane &plane : buffer->planes()) {
		if (last && *last == plane.fd)
			continue;

		DmaSyncer sync(plane.fd, DmaSyncer::SyncType::Read);
		last = &plane.fd;
	}
}

} /* namespace libcamera */
