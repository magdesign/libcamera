/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023, Linaro Ltd
 *
 * Software ISP Image Processing Algorithm module
 */

#include <algorithm>
#include <chrono>
#include <stdint.h>
#include <sys/mman.h>

#include <linux/v4l2-controls.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <libcamera/base/shared_fd.h>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>

#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/ipa_module_info.h>
#include <libcamera/ipa/softisp_ipa_interface.h>

#include "libcamera/internal/software_isp/debayer_params.h"
#include "libcamera/internal/software_isp/swisp_stats.h"
#include "libcamera/internal/yaml_parser.h"

#include "algorithms/adjust.h"
#include "algorithms/af.h"
#include "libipa/agc.h"
#include "libipa/camera_sensor_helper.h"

#include "module.h"

namespace libcamera {
LOG_DEFINE_CATEGORY(IPASoftIsp)

using namespace std::literals::chrono_literals;

namespace ipa::softisp {

/* Maximum number of frame contexts to be held */
static constexpr uint32_t kMaxFrameContexts = 16;

class IPASoftIsp : public ipa::softisp::IPASoftIspInterface, public Module
{
public:
	IPASoftIsp()
		: context_(kMaxFrameContexts)
	{
	}

	~IPASoftIsp();

	int init(const IPASettings &settings,
		 const SharedFD &fdStats,
		 const SharedFD &fdParams,
		 const IPACameraSensorInfo &sensorInfo,
		 const ControlInfoMap &sensorControls,
		 ControlInfoMap *ipaControls,
		 bool *ccmEnabled,
		 bool *lscEnabled,
		 SizeRange *sizeLimits) override;
	int configure(const IPAConfigInfo &configInfo,
		      ControlInfoMap *ipaControls) override;

	int start() override;
	void stop() override;

	void queueRequest(const uint32_t frame, const ControlList &controls) override;
	void computeParams(const uint32_t frame) override;
	void processStats(const uint32_t frame, const uint32_t bufferId,
			  const ControlList &sensorControls) override;
	void processPhase(const uint32_t frame, const float shift,
			  const float confidence) override;

protected:
	std::string logPrefix() const override;

private:
	void updateExposure(double exposureMSV);

	DebayerParams *params_;
	SwIspStatsBuffers *stats_;

	/* Local parameter storage */
	struct IPAContext context_;

	/* Gain of the last frame with known sensor settings */
	float sensorGain_ = 1.0f;

	/* Last lens position sent to the pipeline handler */
	std::optional<int32_t> lastLensPosition_;
};

IPASoftIsp::~IPASoftIsp()
{
	if (stats_)
		munmap(stats_, sizeof(SwIspStatsBuffers));
	if (params_)
		munmap(params_, sizeof(DebayerParams));
}

int IPASoftIsp::init(const IPASettings &settings,
		     const SharedFD &fdStats,
		     const SharedFD &fdParams,
		     const IPACameraSensorInfo &sensorInfo,
		     const ControlInfoMap &sensorControls,
		     ControlInfoMap *ipaControls,
		     bool *ccmEnabled,
		     bool *lscEnabled,
		     SizeRange *sizeLimits)
{
	context_.camHelper = CameraSensorHelperFactoryBase::create(settings.sensorModel);
	if (!context_.camHelper) {
		LOG(IPASoftIsp, Warning)
			<< "Failed to create camera sensor helper for "
			<< settings.sensorModel;
	}

	context_.sensorInfo = sensorInfo;
	context_.sensorControls = sensorControls;

	/* Load the tuning data file */
	File file(settings.configurationFile);
	if (!file.open(File::OpenModeFlag::ReadOnly)) {
		int ret = file.error();
		LOG(IPASoftIsp, Error)
			<< "Failed to open configuration file "
			<< settings.configurationFile << ": " << strerror(-ret);
		return ret;
	}

	std::unique_ptr<ValueNode> data = YamlParser::parse(file);
	if (!data)
		return -EINVAL;

	/* \todo Use the IPA configuration file for real. */
	unsigned int version = (*data)["version"].get<uint32_t>(0);
	LOG(IPASoftIsp, Debug) << "Tuning file version " << version;

	if (!data->contains("algorithms")) {
		LOG(IPASoftIsp, Error) << "Tuning file doesn't contain algorithms";
		return -EINVAL;
	}

	int ret = createAlgorithms(context_, (*data)["algorithms"]);
	if (ret)
		return ret;

	*ccmEnabled = context_.ccmEnabled;
	*lscEnabled = context_.lscEnabled;

	params_ = nullptr;
	stats_ = nullptr;

	if (!fdStats.isValid()) {
		LOG(IPASoftIsp, Error) << "Invalid Statistics handle";
		return -ENODEV;
	}

	if (!fdParams.isValid()) {
		LOG(IPASoftIsp, Error) << "Invalid Parameters handle";
		return -ENODEV;
	}

	{
		void *mem = mmap(nullptr, sizeof(DebayerParams), PROT_WRITE,
				 MAP_SHARED, fdParams.get(), 0);
		if (mem == MAP_FAILED) {
			LOG(IPASoftIsp, Error) << "Unable to map Parameters";
			return -errno;
		}

		params_ = static_cast<DebayerParams *>(mem);
		params_->blackLevel = { { 0.0, 0.0, 0.0 } };
		params_->gamma = 1.0 / algorithms::kDefaultGamma;
		params_->contrastExp = 1.0;
		params_->gains = { { 1.0, 1.0, 1.0 } };
		params_->lscLutVersion = 0;
		params_->lscLut = DebayerParams::identityLscLut;
		/* combinedMatrix is reset for each frame. */
	}

	{
		void *mem = mmap(nullptr, sizeof(SwIspStatsBuffers), PROT_READ,
				 MAP_SHARED, fdStats.get(), 0);
		if (mem == MAP_FAILED) {
			LOG(IPASoftIsp, Error) << "Unable to map Statistics";
			return -errno;
		}

		stats_ = static_cast<SwIspStatsBuffers *>(mem);
	}

	ControlInfoMap::Map ctrlMap = context_.ctrlMap;
	*ipaControls = ControlInfoMap(std::move(ctrlMap), controls::controls);

	sizeLimits->min = Size(0, 0);
	sizeLimits->max = Size(std::numeric_limits<uint32_t>::max(),
			       std::numeric_limits<uint32_t>::max());
	if (data->contains("options")) {
		const ValueNode *options = &(*data)["options"];

		auto get = [&](const char *key, const char *legacyKey, uint32_t def) {
			/* Also accept the misspelled keys of the first version. */
			if (options->contains(key))
				return (*options)[key].get<uint32_t>(def);
			if (legacyKey && options->contains(legacyKey))
				return (*options)[legacyKey].get<uint32_t>(def);
			return def;
		};

		sizeLimits->min.width = get("min_output_width", nullptr, sizeLimits->min.width);
		sizeLimits->min.height = get("min_output_height", "min_output_heigth", sizeLimits->min.height);
		sizeLimits->max.width = get("max_output_width", nullptr, sizeLimits->max.width);
		sizeLimits->max.height = get("max_output_height", "max_output_heigth", sizeLimits->max.height);
	}

	return 0;
}

int IPASoftIsp::configure(const IPAConfigInfo &configInfo, ControlInfoMap *ipaControls)
{
	/* The line length and pixel rate depend on the sensor mode */
	context_.sensorInfo = configInfo.sensorInfo;
	context_.sensorControls = configInfo.sensorControls;
	context_.lensControls = configInfo.lensControls;
	lastLensPosition_.reset();

	/* Clear the IPA context before the streaming session. */
	context_.configuration = {};
	context_.activeState = {};
	context_.frameContexts.clear();

	for (const auto &algo : algorithms()) {
		int ret = algo->configure(context_, configInfo);
		if (ret)
			return ret;
	}

	*ipaControls = { ControlInfoMap::Map(context_.ctrlMap), controls::controls };

	return 0;
}

int IPASoftIsp::start()
{
	return 0;
}

void IPASoftIsp::stop()
{
	context_.frameContexts.clear();
}

void IPASoftIsp::queueRequest(const uint32_t frame, const ControlList &controls)
{
	IPAFrameContext &frameContext = context_.frameContexts.alloc(frame);

	for (const auto &algo : algorithms())
		algo->queueRequest(context_, frame, frameContext, controls);
}

void IPASoftIsp::computeParams(const uint32_t frame)
{
	context_.activeState.combinedMatrix = Matrix<float, 3, 3>::identity();

	IPAFrameContext &frameContext = context_.frameContexts.get(frame);
	for (const auto &algo : algorithms())
		algo->prepare(context_, frame, frameContext, params_);
	params_->combinedMatrix = context_.activeState.combinedMatrix;
	params_->sensorGain = sensorGain_;

	paramsComputed.emit(frame);
}

void IPASoftIsp::processStats(const uint32_t frame,
			      const uint32_t bufferId,
			      const ControlList &sensorControls)
{
	/* The statistics of this frame, in the buffer the ISP wrote them to */
	const SwIspStats *stats =
		&stats_->buffers[std::min<uint32_t>(bufferId, SwIspStatsBuffers::kInvalid)];

	IPAFrameContext &frameContext = context_.frameContexts.get(frame);

	std::tie(frameContext.sensor.exposure, frameContext.sensor.gain) =
		agc::extractControls(sensorControls, context_.camHelper.get());
	sensorGain_ = frameContext.sensor.gain;

	ControlList metadata(controls::controls);
	for (const auto &algo : algorithms())
		algo->process(context_, frame, frameContext, stats, metadata);
	metadataReady.emit(frame, metadata);

	ControlList ctrls(context_.sensorControls);
	agc::prepareControls(ctrls, context_.camHelper.get(),
			     frameContext.agc.exposure, frameContext.agc.gain);
	/* Longer frames for exposures longer than the default frame allows */
	if (context_.sensorControls.count(V4L2_CID_VBLANK))
		ctrls.set(V4L2_CID_VBLANK, static_cast<int32_t>(frameContext.agc.vblank));

	ControlList lensCtrls(context_.lensControls);
	const std::optional<int32_t> &lensPosition = context_.activeState.lens.position;
	if (lensPosition && lensPosition != lastLensPosition_ &&
	    context_.lensControls.idmap().count(V4L2_CID_FOCUS_ABSOLUTE)) {
		lensCtrls.set(V4L2_CID_FOCUS_ABSOLUTE, *lensPosition);
		lastLensPosition_ = lensPosition;
	}

	setSensorControls.emit(ctrls, lensCtrls);
}

/*
 * Phase detection data of a dual pixel sensor, every frame: autofocus can
 * move the lens without waiting for the statistics.
 */
void IPASoftIsp::processPhase(const uint32_t frame, const float shift,
			      const float confidence)
{
	/*
	 * The lens position goes out with the first statistics, which can
	 * come after the first phase detection data: until then the lens is
	 * still where the last stream left it, not where the algorithm thinks
	 * it is. Send it now and skip this measurement.
	 */
	const std::optional<int32_t> &position = context_.activeState.lens.position;
	if (!lastLensPosition_ && position &&
	    context_.lensControls.idmap().count(V4L2_CID_FOCUS_ABSOLUTE)) {
		ControlList lensCtrls(context_.lensControls);
		lensCtrls.set(V4L2_CID_FOCUS_ABSOLUTE, *position);
		lastLensPosition_ = position;
		setLensControls.emit(lensCtrls);
		return;
	}

	for (const auto &algo : algorithms()) {
		auto *af = dynamic_cast<algorithms::Af *>(algo.get());
		if (!af)
			continue;

		if (!af->processPhase(context_, frame, shift, confidence))
			return;

		const std::optional<int32_t> &lensPosition = context_.activeState.lens.position;
		if (!lensPosition || lensPosition == lastLensPosition_ ||
		    !context_.lensControls.idmap().count(V4L2_CID_FOCUS_ABSOLUTE))
			return;

		ControlList lensCtrls(context_.lensControls);
		lensCtrls.set(V4L2_CID_FOCUS_ABSOLUTE, *lensPosition);
		lastLensPosition_ = lensPosition;
		setLensControls.emit(lensCtrls);
		return;
	}
}

std::string IPASoftIsp::logPrefix() const
{
	return "IPASoftIsp";
}

} /* namespace ipa::softisp */

/*
 * External IPA module interface
 */
extern "C" {
const struct IPAModuleInfo ipaModuleInfo = {
	IPA_MODULE_API_VERSION,
	0,
	"softisp",
};

IPAInterface *ipaCreate()
{
	return new ipa::softisp::IPASoftIsp();
}

} /* extern "C" */

} /* namespace libcamera */
