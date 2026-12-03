#include "Plane.h"

#if AP_PLANE_PROFILES_ENABLED

/*
  flight profiles. A profile is a set of values which replace base
  parameters while it is active. The values are written to the base
  parameters in memory only, they are never saved, and the base value
  comes back when the profile is left.
 */

#define PROFILE_VALUE(item) values[uint8_t(PlaneProfile::Item::item)]

const AP_Param::GroupInfo PlaneProfile::var_info[] = {

    // @Param: USE
    // @DisplayName: Profile contents
    // @Description: The groups of values this profile takes over. A group which is not set uses the base parameters.
    // @Bitmask: 1:Rate controller tuning,2:Rates and expo,3:FBWX limits and options,4:FBWX gains,5:Mixer,6:Thrust vectoring
    // @User: Standard
    AP_GROUPINFO("USE", 1, PlaneProfile, use, 0),

    // @Param: RLL_P
    // @DisplayName: Profile roll rate P gain
    // @Description: Replaces RLL_RATE_P. RLL_I, RLL_D, RLL_FF and RLL_IMAX and the PIT_ and YAW_ values replace the matching rate controller parameters.
    // @User: Standard
    AP_GROUPINFO("RLL_P", 2, PlaneProfile, PROFILE_VALUE(RLL_P), 0.08),
    AP_GROUPINFO("RLL_I", 3, PlaneProfile, PROFILE_VALUE(RLL_I), 0.15),
    AP_GROUPINFO("RLL_D", 4, PlaneProfile, PROFILE_VALUE(RLL_D), 0),
    AP_GROUPINFO("RLL_FF", 5, PlaneProfile, PROFILE_VALUE(RLL_FF), 0.345),
    AP_GROUPINFO("RLL_IMAX", 6, PlaneProfile, PROFILE_VALUE(RLL_IMAX), 0.666),
    AP_GROUPINFO("PIT_P", 7, PlaneProfile, PROFILE_VALUE(PIT_P), 0.04),
    AP_GROUPINFO("PIT_I", 8, PlaneProfile, PROFILE_VALUE(PIT_I), 0.15),
    AP_GROUPINFO("PIT_D", 9, PlaneProfile, PROFILE_VALUE(PIT_D), 0),
    AP_GROUPINFO("PIT_FF", 10, PlaneProfile, PROFILE_VALUE(PIT_FF), 0.345),
    AP_GROUPINFO("PIT_IMAX", 11, PlaneProfile, PROFILE_VALUE(PIT_IMAX), 0.666),
    AP_GROUPINFO("YAW_P", 12, PlaneProfile, PROFILE_VALUE(YAW_P), 0.04),
    AP_GROUPINFO("YAW_I", 13, PlaneProfile, PROFILE_VALUE(YAW_I), 0.15),
    AP_GROUPINFO("YAW_D", 14, PlaneProfile, PROFILE_VALUE(YAW_D), 0),
    AP_GROUPINFO("YAW_FF", 15, PlaneProfile, PROFILE_VALUE(YAW_FF), 0.15),
    AP_GROUPINFO("YAW_IMAX", 16, PlaneProfile, PROFILE_VALUE(YAW_IMAX), 0.666),

    // @Param: RLL_RATE
    // @DisplayName: Profile roll rate
    // @Description: Roll rate at full stick. Replaces ACRO_ROLL_RATE and FBWX_RLL_RATE. PIT_RATE and YAW_RATE do the same for pitch and yaw.
    // @Units: deg/s
    // @Range: 10 720
    // @User: Standard
    AP_GROUPINFO("RLL_RATE", 17, PlaneProfile, PROFILE_VALUE(RLL_RATE), 180),
    AP_GROUPINFO("PIT_RATE", 18, PlaneProfile, PROFILE_VALUE(PIT_RATE), 180),
    AP_GROUPINFO("YAW_RATE", 19, PlaneProfile, PROFILE_VALUE(YAW_RATE), 90),

    // @Param: EXPO_R
    // @DisplayName: Profile roll expo
    // @Description: Replaces MAN_EXPO_ROLL. EXPO_P and EXPO_Y replace MAN_EXPO_PITCH and MAN_EXPO_RUDDER.
    // @Units: %
    // @Range: 0 100
    // @User: Standard
    AP_GROUPINFO("EXPO_R", 20, PlaneProfile, PROFILE_VALUE(EXPO_R), 0),
    AP_GROUPINFO("EXPO_P", 21, PlaneProfile, PROFILE_VALUE(EXPO_P), 0),
    AP_GROUPINFO("EXPO_Y", 22, PlaneProfile, PROFILE_VALUE(EXPO_Y), 0),

    // @Param: G_MAX
    // @DisplayName: Profile FBWX limits
    // @Description: Replaces FBWX_G_MAX. G_MIN, AOA_MAX, AOA_MIN, OPTIONS, XOVER_SPD and RAD_SPD replace the FBWX parameters of the same name.
    // @User: Standard
    AP_GROUPINFO("G_MAX", 23, PlaneProfile, PROFILE_VALUE(G_MAX), 4),
    AP_GROUPINFO("G_MIN", 24, PlaneProfile, PROFILE_VALUE(G_MIN), -2),
    AP_GROUPINFO("AOA_MAX", 25, PlaneProfile, PROFILE_VALUE(AOA_MAX), 12),
    AP_GROUPINFO("AOA_MIN", 26, PlaneProfile, PROFILE_VALUE(AOA_MIN), -8),
    AP_GROUPINFO("OPTIONS", 27, PlaneProfile, PROFILE_VALUE(OPTIONS), 7),
    AP_GROUPINFO("XOVER_SPD", 28, PlaneProfile, PROFILE_VALUE(XOVER_SPD), 0),
    AP_GROUPINFO("RAD_SPD", 29, PlaneProfile, PROFILE_VALUE(RAD_SPD), 0),

    // @Param: NZ_P
    // @DisplayName: Profile FBWX gains
    // @Description: Replaces FBWX_NZ_P. NZ_I, SSA_P, AOA_P, KE_GAIN and HOLD_TC replace the FBWX parameters of the same name.
    // @User: Advanced
    AP_GROUPINFO("NZ_P", 30, PlaneProfile, PROFILE_VALUE(NZ_P), 0),
    AP_GROUPINFO("NZ_I", 31, PlaneProfile, PROFILE_VALUE(NZ_I), 0),
    AP_GROUPINFO("SSA_P", 32, PlaneProfile, PROFILE_VALUE(SSA_P), 0),
    AP_GROUPINFO("AOA_P", 33, PlaneProfile, PROFILE_VALUE(AOA_P), 0),
    AP_GROUPINFO("KE_GAIN", 34, PlaneProfile, PROFILE_VALUE(KE_GAIN), 0),
    AP_GROUPINFO("HOLD_TC", 35, PlaneProfile, PROFILE_VALUE(HOLD_TC), 0),

    // @Param: MIX_GAIN
    // @DisplayName: Profile mixing gain
    // @Description: Replaces MIXING_GAIN. DSP_RUDRT replaces DSPOILR_RUD_RATE.
    // @User: Advanced
    AP_GROUPINFO("MIX_GAIN", 36, PlaneProfile, PROFILE_VALUE(MIX_GAIN), 0.5),
    AP_GROUPINFO("DSP_RUDRT", 37, PlaneProfile, PROFILE_VALUE(DSP_RUDRT), 100),

    // @Param: TVC_GAIN
    // @DisplayName: Profile thrust vectoring gain
    // @Description: Replaces FBWX_TVC_GAIN, zero turns thrust vectoring off in this profile. TVC_SPD replaces FBWX_TVC_SPD.
    // @User: Advanced
    AP_GROUPINFO("TVC_GAIN", 38, PlaneProfile, PROFILE_VALUE(TVC_GAIN), 0),
    AP_GROUPINFO("TVC_SPD", 39, PlaneProfile, PROFILE_VALUE(TVC_SPD), 0),

    AP_GROUPEND
};

PlaneProfile::PlaneProfile()
{
    AP_Param::setup_object_defaults(this, var_info);
}

const AP_Param::GroupInfo PlaneProfiles::var_info[] = {

    // @Param: _ENABLE
    // @DisplayName: Flight profiles enable
    // @Description: Enables flight profiles. A profile replaces a set of base parameters while it is selected. Profile 0 is the base parameter set.
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    // @RebootRequired: True
    AP_GROUPINFO_FLAGS("_ENABLE", 1, PlaneProfiles, enable, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: _DEFAULT
    // @DisplayName: Default flight profile
    // @Description: Profile used when neither the profile switch nor the flight mode switch has selected one.
    // @Range: 0 3
    // @User: Standard
    AP_GROUPINFO("_DEFAULT", 2, PlaneProfiles, default_profile, 0),

    // @Param: _AUTO
    // @DisplayName: Flight profile of the automatic modes
    // @Description: Profile used in every flight mode in which the autopilot flies the aircraft, including RTL after a failsafe. The selected profile comes back when a pilot mode is entered.
    // @Range: 0 3
    // @User: Standard
    AP_GROUPINFO("_AUTO", 3, PlaneProfiles, auto_profile, 0),

    // @Param: _BLEND_T
    // @DisplayName: Flight profile blend time
    // @Description: Time taken to move from one profile to the next in flight. The change is immediate when disarmed.
    // @Units: s
    // @Range: 0 5
    // @User: Standard
    AP_GROUPINFO("_BLEND_T", 4, PlaneProfiles, blend_time, 0.5),

    // @Param: _MODE1
    // @DisplayName: Flight profile of flight mode switch position 1
    // @Description: Profile selected when the flight mode switch moves to this position, -1 leaves the profile unchanged. MODE2 to MODE6 do the same for the other positions. The profile switch takes priority.
    // @Range: -1 3
    // @User: Standard
    AP_GROUPINFO("_MODE1", 5, PlaneProfiles, mode_profile[0], -1),
    AP_GROUPINFO("_MODE2", 6, PlaneProfiles, mode_profile[1], -1),
    AP_GROUPINFO("_MODE3", 7, PlaneProfiles, mode_profile[2], -1),
    AP_GROUPINFO("_MODE4", 8, PlaneProfiles, mode_profile[3], -1),
    AP_GROUPINFO("_MODE5", 9, PlaneProfiles, mode_profile[4], -1),
    AP_GROUPINFO("_MODE6", 10, PlaneProfiles, mode_profile[5], -1),

    // @Group: 1_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(profile[0], "1_", 11, PlaneProfiles, PlaneProfile),

    // @Group: 2_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(profile[1], "2_", 12, PlaneProfiles, PlaneProfile),

    // @Group: 3_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(profile[2], "3_", 13, PlaneProfiles, PlaneProfile),

#if AP_PLANE_PROFILES_NUM > 3
    // @Group: 4_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(profile[3], "4_", 14, PlaneProfiles, PlaneProfile),
#endif

    AP_GROUPEND
};

#define PROFILE_TARGET(item, group, name) { PlaneProfile::Item::item, PlaneProfile::Use::group, name }

// the base parameters each profile value is written to
const PlaneProfiles::Target PlaneProfiles::targets[] = {
    PROFILE_TARGET(RLL_P,    TUNE, "RLL_RATE_P"),
    PROFILE_TARGET(RLL_I,    TUNE, "RLL_RATE_I"),
    PROFILE_TARGET(RLL_D,    TUNE, "RLL_RATE_D"),
    PROFILE_TARGET(RLL_FF,   TUNE, "RLL_RATE_FF"),
    PROFILE_TARGET(RLL_IMAX, TUNE, "RLL_RATE_IMAX"),
    PROFILE_TARGET(PIT_P,    TUNE, "PTCH_RATE_P"),
    PROFILE_TARGET(PIT_I,    TUNE, "PTCH_RATE_I"),
    PROFILE_TARGET(PIT_D,    TUNE, "PTCH_RATE_D"),
    PROFILE_TARGET(PIT_FF,   TUNE, "PTCH_RATE_FF"),
    PROFILE_TARGET(PIT_IMAX, TUNE, "PTCH_RATE_IMAX"),
    PROFILE_TARGET(YAW_P,    TUNE, "YAW_RATE_P"),
    PROFILE_TARGET(YAW_I,    TUNE, "YAW_RATE_I"),
    PROFILE_TARGET(YAW_D,    TUNE, "YAW_RATE_D"),
    PROFILE_TARGET(YAW_FF,   TUNE, "YAW_RATE_FF"),
    PROFILE_TARGET(YAW_IMAX, TUNE, "YAW_RATE_IMAX"),
    PROFILE_TARGET(RLL_RATE, RATES, "ACRO_ROLL_RATE"),
    PROFILE_TARGET(PIT_RATE, RATES, "ACRO_PITCH_RATE"),
    PROFILE_TARGET(YAW_RATE, RATES, "ACRO_YAW_RATE"),
    PROFILE_TARGET(EXPO_R,   RATES, "MAN_EXPO_ROLL"),
    PROFILE_TARGET(EXPO_P,   RATES, "MAN_EXPO_PITCH"),
    PROFILE_TARGET(EXPO_Y,   RATES, "MAN_EXPO_RUDDER"),
    PROFILE_TARGET(MIX_GAIN,  MIXER, "MIXING_GAIN"),
    PROFILE_TARGET(DSP_RUDRT, MIXER, "DSPOILR_RUD_RATE"),
#if MODE_FBWX_ENABLED
    PROFILE_TARGET(RLL_RATE, RATES, "FBWX_RLL_RATE"),
    PROFILE_TARGET(PIT_RATE, RATES, "FBWX_PIT_RATE"),
    PROFILE_TARGET(YAW_RATE, RATES, "FBWX_YAW_RATE"),
    PROFILE_TARGET(G_MAX,     LIMITS, "FBWX_G_MAX"),
    PROFILE_TARGET(G_MIN,     LIMITS, "FBWX_G_MIN"),
    PROFILE_TARGET(AOA_MAX,   LIMITS, "FBWX_AOA_MAX"),
    PROFILE_TARGET(AOA_MIN,   LIMITS, "FBWX_AOA_MIN"),
    PROFILE_TARGET(OPTIONS,   LIMITS, "FBWX_OPTIONS"),
    PROFILE_TARGET(XOVER_SPD, LIMITS, "FBWX_XOVER_SPD"),
    PROFILE_TARGET(RAD_SPD,   LIMITS, "FBWX_RAD_SPD"),
    PROFILE_TARGET(NZ_P,    FBWX_GAINS, "FBWX_NZ_P"),
    PROFILE_TARGET(NZ_I,    FBWX_GAINS, "FBWX_NZ_I"),
    PROFILE_TARGET(SSA_P,   FBWX_GAINS, "FBWX_SSA_P"),
    PROFILE_TARGET(AOA_P,   FBWX_GAINS, "FBWX_AOA_P"),
    PROFILE_TARGET(KE_GAIN, FBWX_GAINS, "FBWX_KE_GAIN"),
    PROFILE_TARGET(HOLD_TC, FBWX_GAINS, "FBWX_HOLD_TC"),
    PROFILE_TARGET(TVC_GAIN, TVC, "FBWX_TVC_GAIN"),
    PROFILE_TARGET(TVC_SPD,  TVC, "FBWX_TVC_SPD"),
#endif
};

PlaneProfiles::PlaneProfiles()
{
    AP_Param::setup_object_defaults(this, var_info);
}

void PlaneProfiles::init()
{
    if (!enabled() || initialised) {
        return;
    }
    state = NEW_NOTHROW TargetState[ARRAY_SIZE(targets)];
    if (state == nullptr) {
        return;
    }
    for (uint8_t i=0; i<ARRAY_SIZE(targets); i++) {
        TargetState &s = state[i];
        s.param = AP_Param::find(targets[i].name, &s.type);
        if (s.param != nullptr) {
            s.base = s.from = s.applied = s.param->cast_to_float(s.type);
        }
    }
    initialised = true;
}

// the value a target parameter moves towards
float PlaneProfiles::goal(uint8_t target) const
{
    if (current == 0) {
        return state[target].base;
    }
    const PlaneProfile &p = profile[current-1];
    if (!p.uses(targets[target].group)) {
        return state[target].base;
    }
    return p.value(targets[target].item);
}

// the profile which should be in use now
uint8_t PlaneProfiles::wanted(Reason &reason) const
{
    switch (plane.control_mode->mode_number()) {
    case Mode::Number::MANUAL:
    case Mode::Number::STABILIZE:
    case Mode::Number::TRAINING:
    case Mode::Number::ACRO:
    case Mode::Number::FLY_BY_WIRE_A:
    case Mode::Number::FLY_BY_WIRE_B:
    case Mode::Number::CRUISE:
#if MODE_FBWX_ENABLED
    case Mode::Number::FBWX:
#endif
        break;
    case Mode::Number::AUTOTUNE:
        // autotune saves the gains it finds, so it must work on the
        // base parameters
        reason = Reason::TUNING;
        return 0;
    default:
        reason = Reason::AUTO;
        return valid(auto_profile.get()) ? auto_profile.get() : 0;
    }
    if (plane.autotuning) {
        reason = Reason::TUNING;
        return 0;
    }
    if (valid(switch_selection)) {
        reason = Reason::SWITCH;
        return switch_selection;
    }
    if (valid(mode_selection)) {
        reason = Reason::MODE;
        return mode_selection;
    }
    reason = Reason::STARTUP;
    return valid(default_profile.get()) ? default_profile.get() : 0;
}

void PlaneProfiles::switch_changed(RC_Channel::AuxSwitchPos pos)
{
    switch (pos) {
    case RC_Channel::AuxSwitchPos::LOW:
        switch_selection = 1;
        break;
    case RC_Channel::AuxSwitchPos::MIDDLE:
        switch_selection = 2;
        break;
    case RC_Channel::AuxSwitchPos::HIGH:
        switch_selection = 3;
        break;
    }
}

void PlaneProfiles::mode_switch_changed(uint8_t position)
{
    if (position >= ARRAY_SIZE(mode_profile)) {
        return;
    }
    const int8_t number = mode_profile[position].get();
    if (valid(number)) {
        mode_selection = number;
    }
}

void PlaneProfiles::start_blend(uint8_t number, Reason reason)
{
    const uint8_t previous = current;
    current = number;
    for (uint8_t i=0; i<ARRAY_SIZE(targets); i++) {
        state[i].from = state[i].applied;
    }
    blend_start_ms = AP_HAL::millis();
    blend_progress = 0;
    gcs().send_text(MAV_SEVERITY_INFO, "Profile %u", unsigned(current));
    write_log(previous, current, reason);
}

void PlaneProfiles::update()
{
    if (!initialised) {
        return;
    }

    // a parameter which no longer holds the value written here was
    // set by the user, and what the user set is the new base value
    for (uint8_t i=0; i<ARRAY_SIZE(targets); i++) {
        TargetState &s = state[i];
        if (s.param == nullptr) {
            continue;
        }
        const float value = s.param->cast_to_float(s.type);
        if (!is_equal(value, s.applied)) {
            s.base = value;
        }
    }

    Reason reason {};
    const uint8_t number = wanted(reason);
    if (number != current) {
        start_blend(number, reason);
    }

    if (blend_progress < 1) {
        const float duration = blend_time.get();
        if (!plane.arming.is_armed() || !is_positive(duration)) {
            blend_progress = 1;
        } else {
            blend_progress = constrain_float((AP_HAL::millis() - blend_start_ms) * 0.001 / duration, 0, 1);
        }
    }

    for (uint8_t i=0; i<ARRAY_SIZE(targets); i++) {
        TargetState &s = state[i];
        if (s.param == nullptr) {
            continue;
        }
        float value;
        if (targets[i].item == PlaneProfile::Item::OPTIONS) {
            // a bitmask can not be blended, it changes half way
            value = blend_progress < 0.5 ? s.from : goal(i);
        } else {
            value = s.from + (goal(i) - s.from) * blend_progress;
        }
        if (!is_equal(value, s.applied)) {
            s.param->set_float(value, s.type);
        }
        s.applied = s.param->cast_to_float(s.type);
    }
}

void PlaneProfiles::write_log(uint8_t from, uint8_t to, Reason reason) const
{
#if HAL_LOGGING_ENABLED
    // @LoggerMessage: PRF
    // @Description: Flight profile changes
    // @Field: TimeUS: Time since system startup
    // @Field: From: profile which was in use
    // @Field: To: profile now in use
    // @Field: Rsn: reason for the change, 0 startup, 1 profile switch, 2 flight mode switch, 3 automatic mode, 4 tuning
    AP::logger().Write("PRF", "TimeUS,From,To,Rsn", "QBBB",
                       AP_HAL::micros64(), from, to, uint8_t(reason));
#endif
}

#endif  // AP_PLANE_PROFILES_ENABLED
