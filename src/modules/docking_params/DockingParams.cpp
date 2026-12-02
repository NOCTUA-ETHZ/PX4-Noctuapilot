#include <drivers/drv_hrt.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/docking_config.h>
#include <uORB/topics/parameter_update.h>
#include <cmath>

using namespace time_literals;

class DockingParams : public ModuleBase, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;
	DockingParams() : ModuleParams(nullptr),
		ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default) {}

	static int task_spawn(int, char *[])
	{
		auto *obj = new DockingParams();
		if (!obj) { return -1; }
		desc.object.store(obj);
		desc.task_id = task_id_is_work_queue;
		obj->ScheduleOnInterval(500_ms);
		return 0;
	}
	static int custom_command(int, char *[]) { return print_usage("unknown command"); }
	static int print_usage(const char *reason = nullptr)
	{
		if (reason) { PX4_ERR("%s", reason); }
		PRINT_MODULE_DESCRIPTION("Publishes Noctua docking parameter snapshots over uORB/DDS.");
		PRINT_MODULE_USAGE_NAME("docking_params", "system");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return 0;
	}
private:
	void Run() override
	{
		if (should_exit()) {
			ScheduleClear();
			exit_and_cleanup(desc);
			return;
		}
		parameter_update_s update{};
		if (_first || _parameter_update_sub.update(&update)) {
			updateParams();
		}
		docking_config_s next{};
		next.app_z = _app_z.get();
		next.app_acc = _app_acc.get();
		next.near_vel = _near_vel.get();
		next.near_xy_max = _near_xy_max.get();
		next.final_dist = _final_dist.get();
		next.final_vxy_max = _final_vxy_max.get();
		next.final_vel = _final_vel.get();
		next.data_tout = _data_tout.get();
		next.vision_only = _vision_only.get();
		next.valid = std::isfinite(next.app_z) && next.app_z >= 0.f &&
			std::isfinite(next.app_acc) && next.app_acc >= 0.01f &&
			std::isfinite(next.near_vel) && next.near_vel >= 0.01f &&
			std::isfinite(next.near_xy_max) && next.near_xy_max >= 0.01f &&
			std::isfinite(next.final_dist) && next.final_dist >= 0.01f &&
			std::isfinite(next.final_vxy_max) && next.final_vxy_max >= 0.01f &&
			std::isfinite(next.final_vel) && next.final_vel >= 0.01f &&
			std::isfinite(next.data_tout) && next.data_tout >= 0.05f &&
			(next.vision_only || next.app_z >= next.final_dist) &&
			next.final_vel <= next.near_vel;
		if (_first || next.valid != _last.valid ||
			next.app_z != _last.app_z || next.app_acc != _last.app_acc ||
			next.near_vel != _last.near_vel || next.near_xy_max != _last.near_xy_max ||
			next.final_dist != _last.final_dist || next.final_vxy_max != _last.final_vxy_max ||
			next.final_vel != _last.final_vel || next.data_tout != _last.data_tout ||
			next.vision_only != _last.vision_only) {
			++_revision;
		}
		_first = false;
		next.revision = _revision;
		next.timestamp = hrt_absolute_time();
		_last = next;
		_pub.publish(next);
	}
	bool _first{true};
	uint32_t _revision{0};
	docking_config_s _last{};
	uORB::Publication<docking_config_s> _pub{ORB_ID(docking_config)};
	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};
	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::DCK_APP_Z>) _app_z,
		(ParamFloat<px4::params::DCK_APP_ACC>) _app_acc,
		(ParamFloat<px4::params::DCK_NEAR_VEL>) _near_vel,
		(ParamFloat<px4::params::DCK_NEAR_XY_MAX>) _near_xy_max,
		(ParamFloat<px4::params::DCK_FINAL_DIST>) _final_dist,
		(ParamFloat<px4::params::DCK_FINAL_VXY_MAX>) _final_vxy_max,
		(ParamFloat<px4::params::DCK_FINAL_VEL>) _final_vel,
		(ParamFloat<px4::params::DCK_DATA_TOUT>) _data_tout,
		(ParamInt<px4::params::DCK_VISION_ONLY>) _vision_only
	)
};
ModuleBase::Descriptor DockingParams::desc{task_spawn, custom_command, print_usage};
extern "C" __EXPORT int docking_params_main(int argc, char *argv[])
{
	return ModuleBase::main(DockingParams::desc, argc, argv);
}
