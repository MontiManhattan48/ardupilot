#include "Plane.h"

#if HAL_QUADPLANE_ENABLED

void QuadPlane::clear_tailsitter_takeoff()
{
    tailsitter_takeoff_state = TailsitterTakeoffState::IDLE;
    takeoff_heading_valid = false;
    takeoff_pending = false;
}

void QuadPlane::capture_tailsitter_takeoff_heading()
{
    clear_tailsitter_takeoff();
    if (!takeoff_enabled || !available() || !tailsitter.enabled()) {
        return;
    }

    nav_filter_status status;
    if (!ahrs.get_filter_status(status) || !status.flags.attitude || !ahrs.use_compass()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Tailsitter takeoff: compass or attitude unavailable");
        return;
    }
    if (labs(ahrs_view->pitch_sensor) > 2000 || labs(ahrs_view->roll_sensor) > 2000) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Tailsitter takeoff: stand upright");
        return;
    }

    takeoff_heading_cd = ahrs_view->yaw_sensor;
    float yaw_delta_rad;
    takeoff_yaw_reset_ms = ahrs.getLastYawResetAngle(yaw_delta_rad);
    takeoff_heading_valid = true;
    takeoff_pending = takeoff_switch_selected && plane.control_mode == &plane.mode_qhover;
}

bool QuadPlane::tailsitter_takeoff_estimates_healthy(float &down_m)
{
    nav_filter_status status;
    if (!plane.arming.is_armed_and_safety_off() || !rc().has_valid_input() ||
        SRV_Channels::get_emergency_stop() || !ahrs.get_filter_status(status) ||
        !status.flags.attitude || !status.flags.vert_pos || !status.flags.vert_vel ||
        !ahrs.use_compass() || !ahrs.get_relative_position_D_origin(down_m) || !isfinite(down_m)) {
        return false;
    }

    // Follow estimator resets so the stored direction remains fixed in the physical frame.
    float yaw_delta_rad;
    const uint32_t yaw_reset_ms = ahrs.getLastYawResetAngle(yaw_delta_rad);
    if (yaw_reset_ms != 0 && yaw_reset_ms != takeoff_yaw_reset_ms) {
        takeoff_heading_cd = wrap_360_cd(takeoff_heading_cd + degrees(yaw_delta_rad) * 100.0f);
        takeoff_yaw_reset_ms = yaw_reset_ms;
    }
    return true;
}

void QuadPlane::handle_tailsitter_takeoff_switch(bool selected)
{
    takeoff_switch_selected = selected;
    takeoff_pending = takeoff_enabled && selected && takeoff_heading_valid;
}

void QuadPlane::start_tailsitter_takeoff_when_ready()
{
    if (!takeoff_pending || !takeoff_enabled ||
        !plane.arming.is_armed_and_safety_off() || plane.arming.get_delay_arming() ||
        SRV_Channels::get_emergency_stop()) {
        return;
    }
    takeoff_pending = false;

    if (!takeoff_heading_valid || plane.is_flying() || esc_calibration != 0 ||
        !tailsitter_takeoff_estimates_healthy(takeoff_start_down_m)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Tailsitter takeoff unavailable");
        return;
    }

    float height_delta;
    takeoff_height_reset_ms = ahrs.getLastPosDownReset(height_delta);
    tailsitter_takeoff_state = TailsitterTakeoffState::CLIMB;
    throttle_wait = false;
    gcs().send_text(MAV_SEVERITY_INFO, "Tailsitter takeoff started");
    gcs().send_text(MAV_SEVERITY_INFO, "Takeoff heading: %.1f deg", double(takeoff_heading_cd * 0.01f));
}

bool QuadPlane::run_tailsitter_takeoff_climb()
{
    if (tailsitter_takeoff_state == TailsitterTakeoffState::IDLE) {
        start_tailsitter_takeoff_when_ready();
    }
    if (tailsitter_takeoff_state != TailsitterTakeoffState::CLIMB) {
        if (takeoff_enabled && takeoff_switch_selected && tailsitter.enabled() && !plane.is_flying()) {
            throttle_wait = true;
        }
        return false;
    }

    float down_m;
    if (!tailsitter_takeoff_estimates_healthy(down_m)) {
        tailsitter_takeoff_state = TailsitterTakeoffState::IDLE;
        gcs().send_text(MAV_SEVERITY_WARNING, "Tailsitter takeoff cancelled");
        return false;
    }

    float height_delta;
    const uint32_t height_reset_ms = ahrs.getLastPosDownReset(height_delta);
    if (height_reset_ms != 0 && height_reset_ms != takeoff_height_reset_ms) {
        takeoff_start_down_m += height_delta;
        takeoff_height_reset_ms = height_reset_ms;
    }
    const float height_m = takeoff_start_down_m - down_m;
    const float transition_height_m = constrain_float(takeoff_transition_height, 5.0f, 150.0f);
    const float remaining_m = transition_height_m - height_m;
    const float climb_speed_ms = inertial_nav.get_velocity_z_up_cms() * 0.01f;
    if (remaining_m <= 0.5f && fabsf(climb_speed_ms) <= 2.0f) {
        if (plane.set_mode(plane.mode_fbwb, ModeReason::AUX_FUNCTION)) {
            tailsitter_takeoff_state = TailsitterTakeoffState::TRANSITION;
            return true;
        }
        tailsitter_takeoff_state = TailsitterTakeoffState::IDLE;
        return false;
    }

    const float lean_start_m = constrain_float(takeoff_lean_height, 2.0f, 100.0f);
    const float lean_fraction = constrain_float((height_m - lean_start_m) / 3.0f, 0.0f, 1.0f);
    plane.nav_roll_cd = 0;
    plane.nav_pitch_cd = -100.0f * constrain_float(takeoff_lean_angle, 0.0f, 15.0f) * lean_fraction;
    attitude_control->input_euler_angle_roll_pitch_yaw(
        plane.nav_roll_cd, plane.nav_pitch_cd, takeoff_heading_cd, true);
    set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    const float accel_mss = constrain_float(pilot_accel_z, 0.5f, 5.0f);
    const float speed_limit_ms = constrain_float(pilot_speed_z_max_up, 0.5f, 30.0f);
    const float climb_target_ms = MIN(speed_limit_ms, safe_sqrt(2.0f * accel_mss * MAX(remaining_m, 0.0f)));
    set_climb_rate_cms(climb_target_ms * 100.0f);
    run_z_controller();
    return true;
}

void QuadPlane::finish_tailsitter_takeoff_transition(bool success)
{
    if (tailsitter_takeoff_state != TailsitterTakeoffState::TRANSITION) {
        return;
    }

    float down_m;
    if (success && plane.control_mode == &plane.mode_fbwb && tailsitter_takeoff_estimates_healthy(down_m)) {
        plane.set_target_altitude_current();
        if (!ahrs.home_is_set()) {
            // TECS uses barometric altitude when no home is available.
            plane.target_altitude.amsl_cm = ahrs.get_home().alt + plane.relative_altitude * 100.0f;
        }
        tailsitter_takeoff_state = TailsitterTakeoffState::CRUISE;
    } else {
        tailsitter_takeoff_state = TailsitterTakeoffState::IDLE;
    }
}

#endif
