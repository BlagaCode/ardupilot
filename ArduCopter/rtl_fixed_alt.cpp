#include "Copter.h"

/*
 * RTL_FIX_ALT_M: return at a fixed altitude above home, climbing or descending first
 */

#if MODE_RTL_ENABLED

// allowed RTL_FIX_ALT_M values, other values above zero are constrained to this range
static constexpr float RTL_FIX_ALT_MIN_M = 50.0f;
static constexpr float RTL_FIX_ALT_MAX_M = 120.0f;

// returns the reason RTL_FIX_ALT_M cannot be used, or nullptr if it is not set or can be used
const char *ModeRTL::fixed_alt_conflict() const
{
    if (!is_positive(copter.g2.rtl_fix_alt_m.get())) {
        return nullptr;
    }
#if HAL_RALLY_ENABLED
    if (copter.rally.get_rally_total() > 0) {
        return "clear rally points";
    }
#endif
    if (get_alt_type() != RTLAltType::RELATIVE) {
        return "needs RTL_ALT_TYPE=0";
    }
    return nullptr;
}

// set the return target altitude from RTL_FIX_ALT_M (above home)
// curr_alt_m is the current altitude above home with any position offset removed
// returns false if RTL_FIX_ALT_M is not set or cannot be used, then the normal RTL altitude rules apply
bool ModeRTL::compute_fixed_alt_target(float curr_alt_m)
{
    fixed_alt_active = false;
    if (!is_positive(copter.g2.rtl_fix_alt_m.get())) {
        return false;
    }
    const char *conflict = fixed_alt_conflict();
    if (conflict != nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RTL: fixed alt off, %s", conflict);
        return false;
    }

    float target_alt_m = constrain_float(copter.g2.rtl_fix_alt_m.get(), RTL_FIX_ALT_MIN_M, RTL_FIX_ALT_MAX_M);

    // RTL_CONE_SLOPE limits climbing close to home, never descending
    if ((g.rtl_cone_slope >= RTL_MIN_CONE_SLOPE) && (target_alt_m > curr_alt_m)) {
        const float rtl_return_dist_m = rtl_path.return_target.get_distance(rtl_path.origin_point);
        target_alt_m = MIN(target_alt_m, MAX(rtl_return_dist_m * g.rtl_cone_slope, MAX(curr_alt_m, RTL_ALT_MIN_M)));
    }

    rtl_path.return_target.set_alt_m(target_alt_m, Location::AltFrame::ABOVE_HOME);

#if AP_FENCE_ENABLED
    // stay below the max altitude fence and above the min altitude fence, each in its own altitude frame
    const uint8_t enabled_fences = copter.fence.get_enabled_fences();
    float fence_frame_alt_m;
    if (((enabled_fences & AC_FENCE_TYPE_ALT_MAX) != 0) &&
        rtl_path.return_target.get_alt_m(copter.fence.get_alt_max_frame(), fence_frame_alt_m)) {
        const float fence_alt_max_m = copter.fence.get_safe_alt_max_m();
        if (fence_frame_alt_m > fence_alt_max_m) {
            rtl_path.return_target.alt -= (fence_frame_alt_m - fence_alt_max_m) * 100.0;
        }
    }
    if (((enabled_fences & AC_FENCE_TYPE_ALT_MIN) != 0) &&
        rtl_path.return_target.get_alt_m(copter.fence.get_alt_min_frame(), fence_frame_alt_m)) {
        const float fence_alt_min_m = copter.fence.get_safe_alt_min_m();
        if (fence_frame_alt_m < fence_alt_min_m) {
            rtl_path.return_target.alt += (fence_alt_min_m - fence_frame_alt_m) * 100.0;
        }
    }
#endif

    fixed_alt_active = true;
    return true;
}

// with RTL_FIX_ALT_M active, descend on the way home when further than RTL_FIX_DIST_M from home,
// by moving the climb target to RTL_FIX_DIST_M before home, and report the fixed altitude
// must be called after build_path has set the climb target
void ModeRTL::fixed_alt_update_climb_target()
{
    fixed_alt_sloped = false;
    if (!fixed_alt_active) {
        return;
    }

    const float level_dist_m = copter.g2.rtl_fix_dist_m.get();
    float origin_alt_m;
    float target_alt_m;
    if (is_positive(level_dist_m) &&
        rtl_path.origin_point.get_alt_m(Location::AltFrame::ABOVE_HOME, origin_alt_m) &&
        rtl_path.climb_target.get_alt_m(Location::AltFrame::ABOVE_HOME, target_alt_m) &&
        (target_alt_m < origin_alt_m) &&
        (rtl_path.return_target.get_distance(rtl_path.origin_point) > level_dist_m)) {
        // level-off point: on the line from home to the stopping point, level_dist_m from home, at the fixed altitude
        rtl_path.climb_target = rtl_path.return_target;
        rtl_path.climb_target.offset_bearing(degrees(rtl_path.return_target.get_bearing(rtl_path.origin_point)), level_dist_m);
        fixed_alt_sloped = true;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RTL: fixed alt %.0f m, level %.0f m out", rtl_path.return_target.alt * 0.01f, level_dist_m);
        return;
    }

    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RTL: fixed alt %.0f m", rtl_path.return_target.alt * 0.01f);
}

#endif  // MODE_RTL_ENABLED
