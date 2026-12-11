/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021, Google Inc.
 *
 * Database of camera sensor properties
 */

#pragma once

#include <map>
#include <stdint.h>
#include <string>

#include <libcamera/control_ids.h>
#include <libcamera/geometry.h>

namespace libcamera {

struct CameraSensorProperties {
	struct SensorDelays {
		uint8_t exposureDelay;
		uint8_t gainDelay;
		uint8_t vblankDelay;
		uint8_t hblankDelay;
	};

	static const CameraSensorProperties *get(const std::string &sensor);

	/*
	 * Phase detection data that the sensor sends as a second stream in
	 * the mode of modeSize: size of the data, null when it sends none.
	 */
	struct PhaseDetection {
		enum class Layout {
			Columns,
			Rows,
		};

		Size modeSize;
		Size size;
		Layout layout = Layout::Columns;
	};

	Size unitCellSize;
	std::map<controls::draft::TestPatternModeEnum, int32_t> testPatternModes;
	SensorDelays sensorDelays;
	PhaseDetection phaseDetection = {};
};

} /* namespace libcamera */
