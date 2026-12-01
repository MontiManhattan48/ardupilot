#include "mode.h"
#include "Plane.h"

bool ModeFBWB::_enter()
{
#if HAL_SOARING_ENABLED
    // for ArduSoar soaring_controller
    plane.g2.soaring_controller.init_cruising();
#endif

    plane.set_target_altitude_current();

    return true;
}

void ModeFBWB::update()
{
    // Thanks to Yury MonZon for the altitude limit code!
    plane.nav_roll_cd = plane.channel_roll->norm_input() * plane.roll_limit_cd;
#if HAL_QUADPLANE_ENABLED
    if (quadplane.tailsitter_takeoff_state == QuadPlane::TailsitterTakeoffState::CRUISE) {
        float down_m;
        if (quadplane.tailsitter_takeoff_estimates_healthy(down_m)) {
            const float error_cd = wrap_180_cd(quadplane.takeoff_heading_cd - plane.ahrs.yaw_sensor);
            const float bank_limit_cd = MIN(plane.roll_limit_cd, 1500);
            plane.nav_roll_cd = constrain_float(error_cd * 0.5f, -bank_limit_cd, bank_limit_cd);
            plane.update_load_factor();
            plane.calc_throttle();
            plane.calc_nav_pitch();
            return;
        } else {
            quadplane.tailsitter_takeoff_state = QuadPlane::TailsitterTakeoffState::IDLE;
        }
    }
#endif
    plane.update_load_factor();
    plane.update_fbwb_speed_height();

}

