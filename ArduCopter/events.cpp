#include "Copter.h"

/*
 *       This event will be called when the failsafe changes
 *       boolean failsafe reflects the current state
 */

bool Copter::failsafe_option(FailsafeOption opt) const
{
    return (g2.fs_options & (uint32_t)opt);
}

void Copter::failsafe_radio_on_event()
{
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_RADIO, LogErrorCode::FAILSAFE_OCCURRED);

    // set desired action based on FS_THR_ENABLE parameter
    FailsafeAction desired_action;
    switch ((FS_THR_Action)g.failsafe_throttle) {
        case FS_THR_Action::DISABLED:
            desired_action = FailsafeAction::NONE;
            break;
        case FS_THR_Action::ALWAYS_RTL:
        case FS_THR_Action::CONTINUE_MISSION:
            desired_action = FailsafeAction::RTL;
            break;
        case FS_THR_Action::ALWAYS_SMARTRTL_OR_RTL:
            desired_action = FailsafeAction::SMARTRTL;
            break;
        case FS_THR_Action::ALWAYS_SMARTRTL_OR_LAND:
            desired_action = FailsafeAction::SMARTRTL_LAND;
            break;
        case FS_THR_Action::ALWAYS_LAND:
            desired_action = FailsafeAction::LAND;
            break;
        case FS_THR_Action::AUTO_RTL_OR_RTL:
            desired_action = FailsafeAction::AUTO_DO_LAND_START;
            break;
        case FS_THR_Action::BRAKE_OR_LAND:
            desired_action = FailsafeAction::BRAKE_LAND;
            break;
        default:
            desired_action = FailsafeAction::LAND;
    }

    // Conditions to deviate from FS_THR_ENABLE selection and send specific GCS warning
    if (should_disarm_on_failsafe()) {
        // should immediately disarm when we're on the ground
        announce_failsafe("Radio", "Disarming");
        arming.disarm(AP_Arming::Method::RADIOFAILSAFE);
        desired_action = FailsafeAction::NONE;

    } else if (flightmode->is_landing() && ((battery.has_failsafed() && battery.get_highest_failsafe_priority() <= FAILSAFE_LAND_PRIORITY))) {
        // Allow landing to continue when battery failsafe requires it (not a user option)
        announce_failsafe("Radio + Battery", "Continuing Landing");
        desired_action = FailsafeAction::LAND;

    } else if (flightmode->is_landing() && failsafe_option(FailsafeOption::CONTINUE_IF_LANDING)) {
        // Allow landing to continue when FS_OPTIONS is set to continue landing
        announce_failsafe("Radio", "Continuing Landing");
        desired_action = FailsafeAction::LAND;

    } else if (flightmode->mode_number() == Mode::Number::AUTO && failsafe_option(FailsafeOption::RC_CONTINUE_IF_AUTO)) {
        // Allow mission to continue when FS_OPTIONS is set to continue mission
        announce_failsafe("Radio", "Continuing Auto");
        desired_action = FailsafeAction::NONE;

    } else if ((flightmode->in_guided_mode()) && failsafe_option(FailsafeOption::RC_CONTINUE_IF_GUIDED)) {
        // Allow guided mode to continue when FS_OPTIONS is set to continue in guided mode
        announce_failsafe("Radio", "Continuing Guided Mode");
        desired_action = FailsafeAction::NONE;

    } else {
        announce_failsafe("Radio");
    }

    // Call the failsafe action handler
    do_failsafe_action(desired_action, ModeReason::RADIO_FAILSAFE);
}

// failsafe_off_event - respond to radio contact being regained
void Copter::failsafe_radio_off_event()
{
    // no need to do anything except log the error as resolved
    // user can now override roll, pitch, yaw and throttle and even use flight mode switch to restore previous flight mode
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_RADIO, LogErrorCode::FAILSAFE_RESOLVED);
    gcs().send_text(MAV_SEVERITY_WARNING, "Radio Failsafe Cleared");
}

void Copter::announce_failsafe(const char *type, const char *action_undertaken)
{
    if (action_undertaken != nullptr) {
        gcs().send_text(MAV_SEVERITY_WARNING, "%s Failsafe - %s", type, action_undertaken);
    } else {
        gcs().send_text(MAV_SEVERITY_WARNING, "%s Failsafe", type);
    }
}

void Copter::handle_battery_failsafe(const char *type_str, const int8_t action)
{
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_BATT, LogErrorCode::FAILSAFE_OCCURRED);

    FailsafeAction desired_action = (FailsafeAction)action;

    // Conditions to deviate from BATT_FS_XXX_ACT parameter setting
    if (should_disarm_on_failsafe() && desired_action != FailsafeAction::NONE) {
        // should immediately disarm when we're on the ground
        arming.disarm(AP_Arming::Method::BATTERYFAILSAFE);
        desired_action = FailsafeAction::NONE;
        announce_failsafe("Battery", "Disarming");

    } else if (flightmode->is_landing() && failsafe_option(FailsafeOption::CONTINUE_IF_LANDING) && desired_action != FailsafeAction::NONE) {
        // Allow landing to continue when FS_OPTIONS is set to continue when landing
        desired_action = FailsafeAction::LAND;
        announce_failsafe("Battery", "Continuing Landing");
    } else {
        announce_failsafe("Battery");
    }

    // Battery FS options already use the Failsafe_Options enum. So use them directly.
    do_failsafe_action(desired_action, ModeReason::BATTERY_FAILSAFE);

}

// failsafe_gcs_check - check for ground station failsafe
void Copter::failsafe_gcs_check()
{
#if MODE_BRAKE_ENABLED
    // run the FS_GCS_HOLD countdown, if one is active
    failsafe_gcs_hold_update();
#endif

    // Bypass GCS failsafe checks if disabled or GCS never connected
    if (g.failsafe_gcs == FS_GCS_Action::DISABLED) {
        return;
    }

    const uint32_t gcs_last_seen_ms = gcs().sysid_mygcs_last_seen_time_ms();
    if (gcs_last_seen_ms == 0) {
        return;
    }

    // calc time since last gcs update
    // note: this only looks at the heartbeat from the device id set by sysid_mygcs
    const uint32_t last_gcs_update_ms = millis() - gcs_last_seen_ms;
    const uint32_t gcs_timeout_ms = uint32_t(constrain_float(g2.fs_gcs_timeout * 1000.0f, 0.0f, UINT32_MAX));

    // Determine which event to trigger
    if (last_gcs_update_ms < gcs_timeout_ms && failsafe.gcs) {
        // Recovery from a GCS failsafe
        set_failsafe_gcs(false);
        failsafe_gcs_off_event();

    } else if (last_gcs_update_ms < gcs_timeout_ms && !failsafe.gcs) {
        // No problem, do nothing

    } else if (last_gcs_update_ms > gcs_timeout_ms && failsafe.gcs) {
        // Already in failsafe, do nothing

    } else if (last_gcs_update_ms > gcs_timeout_ms && !failsafe.gcs) {
        // New GCS failsafe event, trigger events
        set_failsafe_gcs(true);
        failsafe_gcs_on_event();
    }
}

// failsafe_gcs_on_event - actions to take when GCS contact is lost
void Copter::failsafe_gcs_on_event(void)
{
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_GCS, LogErrorCode::FAILSAFE_OCCURRED);
    RC_Channels::clear_overrides();

    // convert the desired failsafe response to the FailsafeAction enum
    FailsafeAction desired_action;
    switch ((FS_GCS_Action)g.failsafe_gcs) {
        case FS_GCS_Action::DISABLED:
            desired_action = FailsafeAction::NONE;
            break;
        case FS_GCS_Action::ALWAYS_RTL:
        case FS_GCS_Action::CONTINUE_MISSION:
            desired_action = FailsafeAction::RTL;
            break;
        case FS_GCS_Action::ALWAYS_SMARTRTL_OR_RTL:
            desired_action = FailsafeAction::SMARTRTL;
            break;
        case FS_GCS_Action::ALWAYS_SMARTRTL_OR_LAND:
            desired_action = FailsafeAction::SMARTRTL_LAND;
            break;
        case FS_GCS_Action::ALWAYS_LAND:
            desired_action = FailsafeAction::LAND;
            break;
        case FS_GCS_Action::AUTO_RTL_OR_RTL:
            desired_action = FailsafeAction::AUTO_DO_LAND_START;
            break;
        case FS_GCS_Action::BRAKE_OR_LAND:
            desired_action = FailsafeAction::BRAKE_LAND;
            break;
        default: // if an invalid parameter value is set, the fallback is RTL
            desired_action = FailsafeAction::RTL;
    }

    // Conditions to deviate from FS_GCS_ENABLE parameter setting
    if (!motors->armed()) {
        desired_action = FailsafeAction::NONE;
        announce_failsafe("GCS");

    } else if (should_disarm_on_failsafe()) {
        // should immediately disarm when we're on the ground
        arming.disarm(AP_Arming::Method::GCSFAILSAFE);
        desired_action = FailsafeAction::NONE;
        announce_failsafe("GCS", "Disarming");

    } else if (flightmode->is_landing() && ((battery.has_failsafed() && battery.get_highest_failsafe_priority() <= FAILSAFE_LAND_PRIORITY))) {
        // Allow landing to continue when battery failsafe requires it (not a user option)
        announce_failsafe("GCS + Battery", "Continuing Landing");
        desired_action = FailsafeAction::LAND;

    } else if (flightmode->is_landing() && failsafe_option(FailsafeOption::CONTINUE_IF_LANDING)) {
        // Allow landing to continue when FS_OPTIONS is set to continue landing
        announce_failsafe("GCS", "Continuing Landing");
        desired_action = FailsafeAction::LAND;

    } else if (flightmode->mode_number() == Mode::Number::AUTO && failsafe_option(FailsafeOption::GCS_CONTINUE_IF_AUTO)) {
        // Allow mission to continue when FS_OPTIONS is set to continue mission
        announce_failsafe("GCS", "Continuing Auto Mode");
        desired_action = FailsafeAction::NONE;

    } else if (failsafe_option(FailsafeOption::GCS_CONTINUE_IF_PILOT_CONTROL) && !flightmode->is_autopilot()) {
        // should continue when in a pilot controlled mode because FS_OPTIONS is set to continue in pilot controlled modes
        announce_failsafe("GCS", "Continuing Pilot Control");
        desired_action = FailsafeAction::NONE;
    } else {
        announce_failsafe("GCS");
    }

#if MODE_BRAKE_ENABLED
    // FS_GCS_HOLD: hold in Brake before the RTL, only when the configured action is RTL
    if (desired_action == FailsafeAction::RTL && g.failsafe_gcs == FS_GCS_Action::ALWAYS_RTL) {
        if (gcs_fs_hold.active) {
            // link lost again during the hold: keep the original deadline
            gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe: RTL in %us", unsigned(failsafe_gcs_hold_remaining_s()));
            return;
        }
        if (failsafe_gcs_hold_start()) {
            return;
        }
    } else if (gcs_fs_hold.active) {
        failsafe_gcs_hold_cancel();
    }
#endif

    // Call the failsafe action handler
    do_failsafe_action(desired_action, ModeReason::GCS_FAILSAFE);
}

// failsafe_gcs_off_event - actions to take when GCS contact is restored
void Copter::failsafe_gcs_off_event(void)
{
    gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe Cleared");
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_GCS, LogErrorCode::FAILSAFE_RESOLVED);
}

#if MODE_BRAKE_ENABLED
// the GCS link counts as good for FS_GCS_HOLD while no heartbeat gap is longer than this
static constexpr uint32_t FS_GCS_HOLD_LINK_GAP_MS = 2000;
// interval between countdown messages during the hold
static constexpr uint32_t FS_GCS_HOLD_MSG_INTERVAL_MS = 10000;

// failsafe_gcs_hold_start - try to start the FS_GCS_HOLD hold in Brake mode
// returns false if no hold was started and the RTL should start immediately
bool Copter::failsafe_gcs_hold_start()
{
    if (g2.fs_gcs_hold <= 0) {
        return false;
    }

    // never interrupt a return or a landing that is already in progress
    if (failsafe_gcs_hold_is_returning_or_landing()) {
        return false;
    }

    if (!set_mode(Mode::Number::BRAKE, ModeReason::GCS_FAILSAFE)) {
        // e.g. no position estimate: no hold, RTL (or LAND) immediately
        gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe: Brake failed");
        return false;
    }
    AP_Notify::events.failsafe_mode_change = 1;

    const uint32_t now_ms = millis();
    gcs_fs_hold.active = true;
    gcs_fs_hold.link_good = false;
    gcs_fs_hold.start_ms = now_ms;
    gcs_fs_hold.hold_ms = uint32_t(g2.fs_gcs_hold.get()) * 1000U;
    gcs_fs_hold.link_good_start_ms = 0;
    gcs_fs_hold.last_msg_ms = now_ms;
    gcs_fs_hold.last_mode = Mode::Number::BRAKE;
    gcs_fs_hold.last_reason = ModeReason::GCS_FAILSAFE;
    gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe: Brake, RTL in %us", unsigned(failsafe_gcs_hold_remaining_s()));
    return true;
}

// failsafe_gcs_hold_update - run the FS_GCS_HOLD countdown, called at 3Hz
void Copter::failsafe_gcs_hold_update()
{
    if (!gcs_fs_hold.active) {
        return;
    }

    // landed or disarmed, or the hold has been configured off
    if (!motors->armed() || ap.land_complete ||
        g.failsafe_gcs != FS_GCS_Action::ALWAYS_RTL || g2.fs_gcs_hold <= 0) {
        failsafe_gcs_hold_cancel();
        return;
    }

    const uint32_t now_ms = millis();

    // mode change: cancel the countdown only if it is safe to do so,
    // otherwise accept the new mode but keep the deadline
    const Mode::Number mode = flightmode->mode_number();
    const ModeReason reason = control_mode_reason;
    if (mode != gcs_fs_hold.last_mode || reason != gcs_fs_hold.last_reason) {
        gcs_fs_hold.last_mode = mode;
        gcs_fs_hold.last_reason = reason;
        if (failsafe_gcs_hold_mode_change_cancels(reason)) {
            failsafe_gcs_hold_cancel();
            return;
        }
        gcs_fs_hold.last_msg_ms = now_ms;
        if (failsafe.gcs) {
            gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe: no link, RTL in %us", unsigned(failsafe_gcs_hold_remaining_s()));
        } else {
            gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe: RTL in %us", unsigned(failsafe_gcs_hold_remaining_s()));
        }
    }

    // track the GCS link: good while no heartbeat gap is longer than FS_GCS_HOLD_LINK_GAP_MS
    const uint32_t gcs_last_seen_ms = gcs().sysid_mygcs_last_seen_time_ms();
    const bool link_good = (gcs_last_seen_ms != 0) && (now_ms - gcs_last_seen_ms <= FS_GCS_HOLD_LINK_GAP_MS);
    if (link_good && !gcs_fs_hold.link_good) {
        // a new good-link period starts; re-announce the state as earlier messages may have been lost
        gcs_fs_hold.link_good_start_ms = now_ms;
        gcs_fs_hold.last_msg_ms = now_ms;
        gcs().send_text(MAV_SEVERITY_WARNING, "GCS link back, RTL in %us", unsigned(failsafe_gcs_hold_remaining_s()));
    }
    gcs_fs_hold.link_good = link_good;

    // link good for twice FS_GCS_TIMEOUT: cancel the countdown, remain in Brake
    const uint32_t good_period_ms = uint32_t(constrain_float(g2.fs_gcs_timeout * 2000.0f, 0.0f, UINT32_MAX));
    if (link_good && (now_ms - gcs_fs_hold.link_good_start_ms >= good_period_ms)) {
        gcs_fs_hold.active = false;
        gcs().send_text(MAV_SEVERITY_NOTICE, "GCS link good");
        return;
    }

    // countdown expired: start the configured RTL, unless already returning or landing
    if (now_ms - gcs_fs_hold.start_ms >= gcs_fs_hold.hold_ms) {
        gcs_fs_hold.active = false;
        if (failsafe_gcs_hold_is_returning_or_landing()) {
            gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe: continuing return/landing");
            return;
        }
        do_failsafe_action(FailsafeAction::RTL, ModeReason::GCS_FAILSAFE);
        // report the mode actually entered: RTL falls back to LAND if it cannot start
        gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe: %s", flightmode->name());
        return;
    }

    // periodic countdown message
    if (now_ms - gcs_fs_hold.last_msg_ms >= FS_GCS_HOLD_MSG_INTERVAL_MS) {
        gcs_fs_hold.last_msg_ms = now_ms;
        gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe: RTL in %us", unsigned(failsafe_gcs_hold_remaining_s()));
    }
}

// failsafe_gcs_hold_mode_change_cancels - true if a mode change during the hold may cancel the countdown.
// A cancel must never leave the vehicle without a GCS failsafe while the link is lost: the GCS
// failsafe is edge triggered, so it does not trigger again until the link has come back.
bool Copter::failsafe_gcs_hold_mode_change_cancels(ModeReason reason) const
{
    // b) the pilot changed mode on a healthy RC link
    if ((reason == ModeReason::RC_COMMAND || reason == ModeReason::AUX_FUNCTION) && rc().has_valid_input()) {
        return true;
    }

    // any other change that leaves the vehicle in Brake (e.g. a battery, RC or fence failsafe
    // selecting Brake) keeps the countdown: the vehicle is still holding and the RTL is still
    // wanted. Cancelling here could leave the vehicle in Brake with no RTL, or let a flapping
    // link restart the countdown.
    if (flightmode->mode_number() == Mode::Number::BRAKE) {
        return false;
    }

    // a) the GCS link is back: a later link loss triggers the GCS failsafe again
    if (!failsafe.gcs) {
        return true;
    }

    // c) the vehicle is returning or landing, or another failsafe has taken over
    if (failsafe_gcs_hold_is_returning_or_landing()) {
        return true;
    }
    switch (reason) {
    case ModeReason::RADIO_FAILSAFE:
    case ModeReason::BATTERY_FAILSAFE:
    case ModeReason::GCS_FAILSAFE:
    case ModeReason::EKF_FAILSAFE:
    case ModeReason::GPS_GLITCH:
    case ModeReason::FENCE_BREACHED:
    case ModeReason::TERRAIN_FAILSAFE:
    case ModeReason::CRASH_FAILSAFE:
    case ModeReason::FAILSAFE:
    case ModeReason::TERMINATE:
    case ModeReason::DEADRECKON_FAILSAFE:
        return true;
    default:
        // e.g. GCS command, scripting or ADS-B avoidance while the link is lost
        return false;
    }
}

// failsafe_gcs_hold_is_returning_or_landing - true if the vehicle is returning home or landing
bool Copter::failsafe_gcs_hold_is_returning_or_landing() const
{
    switch (flightmode->mode_number()) {
    case Mode::Number::RTL:
    case Mode::Number::SMART_RTL:
    case Mode::Number::LAND:
    case Mode::Number::AUTO_RTL:
        return true;
#if MODE_AUTO_ENABLED
    case Mode::Number::AUTO:
        // a mission return-to-launch leg counts as returning
        return mode_auto.mission.get_current_nav_id() == MAV_CMD_NAV_RETURN_TO_LAUNCH ||
               flightmode->is_landing();
#endif
    default:
        return flightmode->is_landing();
    }
}

// failsafe_gcs_hold_cancel - cancel the FS_GCS_HOLD countdown, keeping the current mode
void Copter::failsafe_gcs_hold_cancel()
{
    if (!gcs_fs_hold.active) {
        return;
    }
    gcs_fs_hold.active = false;
    gcs().send_text(MAV_SEVERITY_NOTICE, "GCS Failsafe: hold cancelled");
}

// failsafe_gcs_hold_remaining_s - seconds left until the FS_GCS_HOLD RTL, rounded up
uint32_t Copter::failsafe_gcs_hold_remaining_s() const
{
    const uint32_t elapsed_ms = millis() - gcs_fs_hold.start_ms;
    if (elapsed_ms >= gcs_fs_hold.hold_ms) {
        return 0;
    }
    return (gcs_fs_hold.hold_ms - elapsed_ms + 999U) / 1000U;
}
#endif  // MODE_BRAKE_ENABLED

// executes terrain failsafe if data is missing for longer than a few seconds
void Copter::failsafe_terrain_check()
{
    // trigger within <n> milliseconds of failures while in various modes
    bool timeout = (failsafe.terrain_last_failure_ms - failsafe.terrain_first_failure_ms) > FS_TERRAIN_TIMEOUT_MS;
    bool trigger_event = timeout && flightmode->requires_terrain_failsafe();

    // check for clearing of event
    if (trigger_event != failsafe.terrain) {
        if (trigger_event) {
            failsafe_terrain_on_event();
        } else {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_TERRAIN, LogErrorCode::ERROR_RESOLVED);
            failsafe.terrain = false;
        }
    }
}

// set terrain data status (found or not found)
void Copter::failsafe_terrain_set_status(bool data_ok)
{
    uint32_t now = millis();

    // record time of first and latest failures (i.e. duration of failures)
    if (!data_ok) {
        failsafe.terrain_last_failure_ms = now;
        if (failsafe.terrain_first_failure_ms == 0) {
            failsafe.terrain_first_failure_ms = now;
        }
    } else {
        // failures cleared after 0.1 seconds of persistent successes
        if (now - failsafe.terrain_last_failure_ms > 100) {
            failsafe.terrain_last_failure_ms = 0;
            failsafe.terrain_first_failure_ms = 0;
        }
    }
}

// terrain failsafe action
void Copter::failsafe_terrain_on_event()
{
    failsafe.terrain = true;
    switch (wp_nav->get_terrain_source()) {
    case AC_WPNav::TerrainSource::TERRAIN_FROM_TERRAINDATABASE:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,"Failsafe: Terrain %s", "data missing");
        break;
    case AC_WPNav::TerrainSource::TERRAIN_FROM_RANGEFINDER:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,"Failsafe: Terrain %s", "Rangefinder Unhealthy");
        break;
    case AC_WPNav::TerrainSource::TERRAIN_UNAVAILABLE:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,"Failsafe: Terrain %s", "Unavailable");
        break;
    }

    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_TERRAIN, LogErrorCode::FAILSAFE_OCCURRED);

    if (should_disarm_on_failsafe()) {
        arming.disarm(AP_Arming::Method::TERRAINFAILSAFE);
#if MODE_RTL_ENABLED
    } else if (flightmode->mode_number() == Mode::Number::RTL) {
        mode_rtl.restart_without_terrain();
#endif
    } else {
        set_mode_RTL_or_land_with_pause(ModeReason::TERRAIN_FAILSAFE);
    }
}

// check for gps glitch failsafe
void Copter::gpsglitch_check()
{
    const bool gps_glitching = AP::ahrs().configured_backend_has_status(AP_AHRS::Status::GPS_GLITCHING);

    // log start or stop of gps glitch.  AP_Notify update is handled from within AP_AHRS
    if (ap.gps_glitching != gps_glitching) {
        ap.gps_glitching = gps_glitching;
        if (gps_glitching) {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::GPS, LogErrorCode::GPS_GLITCH);
            gcs().send_text(MAV_SEVERITY_CRITICAL,"GPS Glitch or Compass error");
        } else {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::GPS, LogErrorCode::ERROR_RESOLVED);
            gcs().send_text(MAV_SEVERITY_CRITICAL,"Glitch cleared");
        }
    }
}

// dead reckoning alert and failsafe
void Copter::failsafe_deadreckon_check()
{
    // update dead reckoning state
    const char* dr_prefix_str = "Dead Reckoning";

    // get EKF filter status
    const bool ekf_dead_reckoning = AP::ahrs().configured_backend_has_status(AP_AHRS::Status::DEAD_RECKONING);

    // alert user to start or stop of dead reckoning
    const uint32_t now_ms = AP_HAL::millis();
    if (dead_reckoning.active != ekf_dead_reckoning) {
        dead_reckoning.active = ekf_dead_reckoning;
        if (dead_reckoning.active) {
            dead_reckoning.start_ms = now_ms;
            gcs().send_text(MAV_SEVERITY_CRITICAL,"%s started", dr_prefix_str);
        } else {
            dead_reckoning.start_ms = 0;
            dead_reckoning.timeout = false;
            gcs().send_text(MAV_SEVERITY_CRITICAL,"%s stopped", dr_prefix_str);
        }
    }

    // check for timeout
    if (dead_reckoning.active && !dead_reckoning.timeout) {
        const uint32_t dr_timeout_ms = uint32_t(constrain_float(g2.failsafe_dr_timeout * 1000.0f, 0.0f, UINT32_MAX));
        if (now_ms - dead_reckoning.start_ms > dr_timeout_ms) {
            dead_reckoning.timeout = true;
            gcs().send_text(MAV_SEVERITY_CRITICAL,"%s timeout", dr_prefix_str);
        }
    }

    // exit immediately if deadreckon failsafe is disabled
    if (g2.failsafe_dr_enable <= 0) {
        failsafe.deadreckon = false;
        return;
    }

    // check for failsafe action
    if (failsafe.deadreckon != ekf_dead_reckoning) {
        failsafe.deadreckon = ekf_dead_reckoning;

        // only take action in modes requiring position estimate
        if (failsafe.deadreckon && copter.flightmode->requires_position()) {

            // log error
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_DEADRECKON, LogErrorCode::FAILSAFE_OCCURRED);

            // immediately disarm while landed
            if (should_disarm_on_failsafe()) {
                arming.disarm(AP_Arming::Method::DEADRECKON_FAILSAFE);
                return;
            }

            // take user specified action
            do_failsafe_action((FailsafeAction)g2.failsafe_dr_enable.get(), ModeReason::DEADRECKON_FAILSAFE);
        }
    }
}

// set_mode_RTL_or_land_with_pause - sets mode to RTL if possible or LAND with 4 second delay before descent starts
//  this is always called from a failsafe so we trigger notification to pilot
void Copter::set_mode_RTL_or_land_with_pause(ModeReason reason)
{
#if MODE_RTL_ENABLED
    // attempt to switch to RTL, if this fails then switch to Land
    if (set_mode(Mode::Number::RTL, reason)) {
        AP_Notify::events.failsafe_mode_change = 1;
        return;
    }
#endif
    // set mode to land will trigger mode change notification to pilot
    set_mode_land_with_pause(reason);
}

// set_mode_SmartRTL_or_land_with_pause - sets mode to SMART_RTL if possible or LAND with 4 second delay before descent starts
// this is always called from a failsafe so we trigger notification to pilot
void Copter::set_mode_SmartRTL_or_land_with_pause(ModeReason reason)
{
#if MODE_SMARTRTL_ENABLED
    // attempt to switch to SMART_RTL, if this failed then switch to Land
    if (set_mode(Mode::Number::SMART_RTL, reason)) {
        AP_Notify::events.failsafe_mode_change = 1;
        return;
    }
#endif
    gcs().send_text(MAV_SEVERITY_WARNING, "SmartRTL Unavailable, Using Land Mode");
    set_mode_land_with_pause(reason);
}

// set_mode_SmartRTL_or_RTL - sets mode to SMART_RTL if possible or RTL if possible or LAND with 4 second delay before descent starts
// this is always called from a failsafe so we trigger notification to pilot
void Copter::set_mode_SmartRTL_or_RTL(ModeReason reason)
{
#if MODE_SMARTRTL_ENABLED
    // attempt to switch to SmartRTL, if this failed then attempt to RTL
    // if that fails, then land
    if (set_mode(Mode::Number::SMART_RTL, reason)) {
        AP_Notify::events.failsafe_mode_change = 1;
        return;
    }
#endif
    gcs().send_text(MAV_SEVERITY_WARNING, "SmartRTL Unavailable, Trying RTL Mode");
    set_mode_RTL_or_land_with_pause(reason);
}

// Sets mode to Auto and jumps to DO_LAND_START, as set with AUTO_RTL param
// This can come from failsafe or RC option
void Copter::set_mode_auto_do_land_start_or_RTL(ModeReason reason)
{
#if MODE_AUTO_ENABLED
    if (set_mode(Mode::Number::AUTO_RTL, reason)) {
        AP_Notify::events.failsafe_mode_change = 1;
        return;
    }
#endif

    gcs().send_text(MAV_SEVERITY_WARNING, "Trying RTL Mode");
    set_mode_RTL_or_land_with_pause(reason);
}

// Sets mode to Brake or LAND with 4 second delay before descent starts
// This can come from failsafe or RC option
void Copter::set_mode_brake_or_land_with_pause(ModeReason reason)
{
#if MODE_BRAKE_ENABLED
    if (set_mode(Mode::Number::BRAKE, reason)) {
        AP_Notify::events.failsafe_mode_change = 1;
        return;
    }
#endif

    gcs().send_text(MAV_SEVERITY_WARNING, "Trying Land Mode");
    set_mode_land_with_pause(reason);
}

bool Copter::should_disarm_on_failsafe() {
#if ARMING_DELAY_MS > 0
    if (ap.in_arming_delay) {
        return true;
    }
#endif

    switch (flightmode->mode_number()) {
        case Mode::Number::STABILIZE:
        case Mode::Number::ACRO:
            // if throttle is zero OR vehicle is landed disarm motors
            return ap.throttle_zero || ap.land_complete;
        case Mode::Number::AUTO:
        case Mode::Number::AUTO_RTL:
            // if mission has not started AND vehicle is landed, disarm motors
            return !ap.auto_armed && ap.land_complete;
        default:
            // used for AltHold, Guided, Loiter, RTL, Circle, Drift, Sport, Flip, Autotune, PosHold
            // if landed disarm
            return ap.land_complete;
    }
}


void Copter::do_failsafe_action(FailsafeAction action, ModeReason reason){

    // Execute the specified desired_action
    switch (action) {
        case FailsafeAction::NONE:
            return;
        case FailsafeAction::LAND:
            set_mode_land_with_pause(reason);
            break;
        case FailsafeAction::RTL:
            set_mode_RTL_or_land_with_pause(reason);
            break;
        case FailsafeAction::SMARTRTL:
            set_mode_SmartRTL_or_RTL(reason);
            break;
        case FailsafeAction::SMARTRTL_LAND:
            set_mode_SmartRTL_or_land_with_pause(reason);
            break;
        case FailsafeAction::TERMINATE: {
#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
            g2.afs.gcs_terminate(true, "Failsafe");
#else
            arming.disarm(AP_Arming::Method::FAILSAFE_ACTION_TERMINATE);
#endif
            break;
        }
        case FailsafeAction::AUTO_DO_LAND_START:
            set_mode_auto_do_land_start_or_RTL(reason);
            break;
        case FailsafeAction::BRAKE_LAND:
            set_mode_brake_or_land_with_pause(reason);
            break;
    }

#if AP_GRIPPER_ENABLED
    if (failsafe_option(FailsafeOption::RELEASE_GRIPPER)) {
        gripper.release();
    }
#endif
}

