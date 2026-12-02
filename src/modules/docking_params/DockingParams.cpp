#include <drivers/drv_hrt.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/debug_array.h>
#include <uORB/topics/parameter_update.h>
#include <cmath>
#include <cstring>
using namespace time_literals;
class DockingParams : public ModuleBase, public ModuleParams, public px4::ScheduledWorkItem
{
public:
 static Descriptor desc;
 DockingParams() : ModuleParams(nullptr), ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default) {}
 static int task_spawn(int, char *[]) {
  auto *obj = new DockingParams(); if (!obj) { return -1; }
  desc.object.store(obj); desc.task_id = task_id_is_work_queue; obj->ScheduleOnInterval(500_ms); return 0;
 }
 static int custom_command(int, char *[]) { return print_usage("unknown command"); }
 static int print_usage(const char *reason = nullptr) {
  if (reason) { PX4_ERR("%s", reason); }
  PRINT_MODULE_DESCRIPTION("Publishes Noctua docking parameter snapshots over standard DebugArray DDS.");
  PRINT_MODULE_USAGE_NAME("docking_params", "system"); PRINT_MODULE_USAGE_COMMAND("start");
  PRINT_MODULE_USAGE_DEFAULT_COMMANDS(); return 0;
 }
private:
 void Run() override {
  if (should_exit()) { ScheduleClear(); exit_and_cleanup(desc); return; }
  parameter_update_s update{};
  if (_first || _parameter_update_sub.update(&update)) { updateParams(); }
  debug_array_s next{}; next.timestamp = hrt_absolute_time(); next.id = 1;
  std::strncpy(next.name, "DCK_CONFIG", sizeof(next.name));
  next.data[0] = _app_z.get(); next.data[1] = _app_acc.get();
  next.data[2] = _near_vel.get(); next.data[3] = _near_xy_max.get();
  next.data[4] = _final_dist.get(); next.data[5] = _final_vxy_max.get();
  next.data[6] = _final_vel.get(); next.data[7] = _data_tout.get();
  next.data[8] = _vision_only.get() ? 1.f : 0.f;
  const bool valid = std::isfinite(next.data[0]) && next.data[0] >= 0.f && next.data[0] <= 100.f &&
   std::isfinite(next.data[1]) && next.data[1] >= .01f && next.data[1] <= 20.f &&
   std::isfinite(next.data[2]) && next.data[2] >= .01f && next.data[2] <= 5.f &&
   std::isfinite(next.data[3]) && next.data[3] >= .01f && next.data[3] <= 10.f &&
   std::isfinite(next.data[4]) && next.data[4] >= .01f && next.data[4] <= 20.f &&
   std::isfinite(next.data[5]) && next.data[5] >= .01f && next.data[5] <= 5.f &&
   std::isfinite(next.data[6]) && next.data[6] >= .01f && next.data[6] <= 2.f &&
   std::isfinite(next.data[7]) && next.data[7] >= .05f && next.data[7] <= 2.f &&
   (_vision_only.get() == 0 || _vision_only.get() == 1) &&
   (_vision_only.get() != 0 || next.data[0] >= next.data[4]) && next.data[6] <= next.data[2];
  next.data[10] = valid ? 1.f : 0.f;
  if (_first || std::memcmp(next.data, _last.data, 9 * sizeof(float)) != 0) { ++_revision; }
  next.data[9] = static_cast<float>(_revision); _first = false; _last = next; _pub.publish(next);
 }
 bool _first{true}; uint32_t _revision{0}; debug_array_s _last{};
 uORB::Publication<debug_array_s> _pub{ORB_ID(debug_array)};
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
extern "C" __EXPORT int docking_params_main(int argc, char *argv[]) { return ModuleBase::main(DockingParams::desc, argc, argv); }
