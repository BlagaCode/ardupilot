#include "Copter.h"

/*
 * FS_GCS_HOLD: hold in Brake mode for a while before the GCS failsafe RTL
 */

#if MODE_BRAKE_ENABLED

// failsafe_gcs_hold_on_event - called when the GCS failsafe triggers
// returns true if the hold handles the failsafe and no failsafe action should be taken now
bool Copter::failsafe_gcs_hold_on_event(FailsafeAction desired_action)
{
    // hold only when the configured action is RTL
    if (desired_action == FailsafeAction::RTL && g.failsafe_gcs == FS_GCS_ENABLED_ALWAYS_RTL) {
        if (gcs_fs_hold.active) {
            // link lost again during the hold: keep the original deadline
            gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe: RTL in %us", unsigned(failsafe_gcs_hold_remaining_s()));
            return true;
        }
        return failsafe_gcs_hold_start();
    }
    if (gcs_fs_hold.active) {
        failsafe_gcs_hold_cancel();
    }
    return false;
}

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
        g.failsafe_gcs != FS_GCS_ENABLED_ALWAYS_RTL || g2.fs_gcs_hold <= 0) {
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
