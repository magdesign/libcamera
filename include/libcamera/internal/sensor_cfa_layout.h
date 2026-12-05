/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026 Frederic Laing
 */

#pragma once

#include <algorithm>
#include <string_view>
#include <vector>

#include <libcamera/geometry.h>

namespace libcamera {

struct SensorCfaLayout {
	Size nativeCellSize;
	Size softwareIspInputCellSize;

	unsigned int minimumDebinFactor() const
	{
		return 2 * std::max(nativeCellSize.width, nativeCellSize.height);
	}

	bool softwareIspNeedsCellCollapse() const
	{
		return softwareIspInputCellSize != Size(1, 1);
	}
};

/*
 * Phase detection autofocus pixels the sensor leaves in its output, at fixed
 * positions within a tile that repeats over the frame. They have a different
 * sensitivity than their neighbours of the same colour and show as a grid of
 * dots unless they are replaced.
 */
struct SensorPdafPixels {
	/* Sensor output size the pattern was measured at. */
	Size outputSize;
	/* Size of the repeating tile, from the top left of the output. */
	Size tile;
	/* Positions within the tile. */
	std::vector<Point> pixels;

	bool appliesTo(const Size &size) const
	{
		return !pixels.empty() && size == outputSize;
	}
};

inline SensorPdafPixels sensorPdafPixels(std::string_view model)
{
	/*
	 * Measured on raw frames of flat scenes: two pixels per 8x16 tile,
	 * both on the same colour, 1.36 times as bright as their neighbours.
	 */
	if (model == "imx376")
		return { { 2592, 1940 }, { 8, 16 }, { { 5, 9 }, { 1, 13 } } };

	return {};
}

inline SensorCfaLayout sensorCfaLayout(std::string_view model)
{
	/*
	 * Native cell size describes the sensor construction. The software ISP
	 * input size separately describes whether that pipeline receives physical
	 * same-colour cells or an ordinary Bayer stream produced by the sensor.
	 */
	if (model == "imx371")
		return { { 2, 2 }, { 2, 2 } };
	if (model == "imx708" || model == "imx708_wide" ||
	    model == "imx708_noir" || model == "imx708_wide_noir")
		return { { 2, 2 }, { 1, 1 } };

	return { { 1, 1 }, { 1, 1 } };
}

} /* namespace libcamera */
