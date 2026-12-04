#include "Plane.h"

#if AP_PLANE_PROFILES_ENABLED

/*
  flight profiles. A profile is a set of values which replace base
  parameters while it is active. The values are written to the base
  parameters in memory only, they are never saved, and the base value
  comes back when the profile is left.
 */

const AP_Param::GroupInfo PlaneProfileServo::var_info[] = {

    // @Param: CH
    // @DisplayName: Profile servo output
    // @Description: Servo output this slot sets up while the profile is active, zero for a slot which is not used. The other values of the slot replace the SERVOn parameters of that output.
    // @Range: 0 32
    // @User: Standard
    AP_GROUPINFO("CH", 1, PlaneProfileServo, chan, 0),

    // @Param: FUNC
    // @DisplayName: Profile servo function
    // @Description: Replaces SERVOn_FUNCTION. Only control surface functions can be used.
    // @Values: 0:Disabled,2:Flap,3:AutoFlap,4:Aileron,16:DiffSpoilerLeft1,17:DiffSpoilerRight1,19:Elevator,21:Rudder,24:FlaperonLeft,25:FlaperonRight,77:ElevonLeft,78:ElevonRight,79:VTailLeft,80:VTailRight,86:DiffSpoilerLeft2,87:DiffSpoilerRight2,110:Airbrakes
    // @User: Standard
    AP_GROUPINFO("FUNC", 2, PlaneProfileServo, function, 0),

    // @Param: MIN
    // @DisplayName: Profile servo minimum
    // @Description: Replaces SERVOn_MIN
    // @Units: PWM
    // @Range: 800 2200
    // @User: Standard
    AP_GROUPINFO("MIN", 3, PlaneProfileServo, servo_min, 1100),

    // @Param: MAX
    // @DisplayName: Profile servo maximum
    // @Description: Replaces SERVOn_MAX
    // @Units: PWM
    // @Range: 800 2200
    // @User: Standard
    AP_GROUPINFO("MAX", 4, PlaneProfileServo, servo_max, 1900),

    // @Param: TRIM
    // @DisplayName: Profile servo trim
    // @Description: Replaces SERVOn_TRIM
    // @Units: PWM
    // @Range: 800 2200
    // @User: Standard
    AP_GROUPINFO("TRIM", 5, PlaneProfileServo, servo_trim, 1500),

    // @Param: REV
    // @DisplayName: Profile servo reverse
    // @Description: Replaces SERVOn_REVERSED
    // @Values: 0:Normal,1:Reversed
    // @User: Standard
    AP_GROUPINFO("REV", 6, PlaneProfileServo, reversed, 0),

    AP_GROUPEND
};

PlaneProfileServo::PlaneProfileServo()
{
    AP_Param::setup_object_defaults(this, var_info);
}

float PlaneProfileServo::value(Field field) const
{
    switch (field) {
    case Field::FUNCTION:
        return function.get();
    case Field::MIN:
        return servo_min.get();
    case Field::MAX:
        return servo_max.get();
    case Field::TRIM:
        return servo_trim.get();
    case Field::REVERSED:
        return reversed.get();
    case Field::NUM_FIELDS:
        break;
    }
    return 0;
}

#define PROFILE_VALUE(item) values[uint8_t(PlaneProfile::Item::item)]

const AP_Param::GroupInfo PlaneProfile::var_info[] = {

    // @Param: USE
    // @DisplayName: Profile contents
    // @Description: The groups of values this profile takes over. A group which is not set uses the base parameters.
    // @Bitmask: 0:Servo outputs,1:Rate controller tuning,2:Rates and expo,3:FBWX limits and options,4:FBWX gains,5:Mixer,6:Thrust vectoring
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

    // @Group: S1_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[0], "S1_", 40, PlaneProfile, PlaneProfileServo),

    // @Group: S2_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[1], "S2_", 41, PlaneProfile, PlaneProfileServo),

    // @Group: S3_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[2], "S3_", 42, PlaneProfile, PlaneProfileServo),

    // @Group: S4_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[3], "S4_", 43, PlaneProfile, PlaneProfileServo),

    // @Group: S5_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[4], "S5_", 44, PlaneProfile, PlaneProfileServo),

    // @Group: S6_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[5], "S6_", 45, PlaneProfile, PlaneProfileServo),

    // @Group: S7_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[6], "S7_", 46, PlaneProfile, PlaneProfileServo),

    // @Group: S8_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[7], "S8_", 47, PlaneProfile, PlaneProfileServo),

    // @Group: S9_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[8], "S9_", 48, PlaneProfile, PlaneProfileServo),

    // @Group: S10_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[9], "S10_", 49, PlaneProfile, PlaneProfileServo),

    // @Group: S11_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[10], "S11_", 50, PlaneProfile, PlaneProfileServo),

    // @Group: S12_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[11], "S12_", 51, PlaneProfile, PlaneProfileServo),

    // @Group: S13_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[12], "S13_", 52, PlaneProfile, PlaneProfileServo),

    // @Group: S14_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[13], "S14_", 53, PlaneProfile, PlaneProfileServo),

    // @Group: S15_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[14], "S15_", 54, PlaneProfile, PlaneProfileServo),

    // @Group: S16_
    // @Path: profiles.cpp
    AP_SUBGROUPINFO(servo[15], "S16_", 55, PlaneProfile, PlaneProfileServo),

    AP_GROUPEND
};

PlaneProfile::PlaneProfile()
{
    AP_Param::setup_object_defaults(this, var_info);
}

const PlaneProfileServo *PlaneProfile::servo_for(uint8_t channel) const
{
    if (!uses(Use::SERVOS)) {
        return nullptr;
    }
    for (const auto &s : servo) {
        if (s.channel() == channel + 1U) {
            return &s;
        }
    }
    return nullptr;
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
    tuning_param = AP_Param::find("TUNE_PARAM", &tuning_type);

    static const char * const field_names[] = { "FUNCTION", "MIN", "MAX", "TRIM", "REVERSED" };
    servo_state = NEW_NOTHROW ServoState[NUM_SERVO_CHANNELS];
    if (servo_state == nullptr) {
        return;
    }
    for (uint8_t i=0; i<NUM_SERVO_CHANNELS; i++) {
        ServoState &s = servo_state[i];
        for (uint8_t f=0; f<ARRAY_SIZE(field_names); f++) {
            char name[AP_MAX_NAME_SIZE+1];
            hal.util->snprintf(name, sizeof(name), "SERVO%u_%s", unsigned(i+1), field_names[f]);
            s.param[f] = AP_Param::find(name, &s.type[f]);
            if (s.param[f] != nullptr) {
                s.base[f] = s.applied[f] = s.param[f]->cast_to_float(s.type[f]);
            }
        }
    }
    initialised = true;
}

/*
  check the servo setup a profile gives. Returns nullptr if the
  aircraft can be flown with it, or what is wrong with it
 */
const char *PlaneProfiles::check(uint8_t number) const
{
    if (number == 0) {
        return nullptr;
    }
    const PlaneProfile &p = profile[number-1];
    if (!p.uses(PlaneProfile::Use::SERVOS)) {
        return nullptr;
    }
    const uint8_t function_field = uint8_t(PlaneProfileServo::Field::FUNCTION);
    uint32_t seen = 0;
    for (uint8_t i=0; i<AP_PLANE_PROFILE_SERVOS; i++) {
        const PlaneProfileServo &s = p.get_servo(i);
        const uint8_t channel = s.channel();
        if (channel == 0) {
            continue;
        }
        if (channel > NUM_SERVO_CHANNELS) {
            return "bad output";
        }
        if (seen & (1U << (channel-1))) {
            return "output used twice";
        }
        seen |= 1U << (channel-1);
        const auto function = SRV_Channel::Function(int16_t(s.value(PlaneProfileServo::Field::FUNCTION)));
        const auto base_function = SRV_Channel::Function(int16_t(servo_state[channel-1].base[function_field]));
        if (function != SRV_Channel::k_none && !SRV_Channel::is_control_surface(function)) {
            return "not a control surface";
        }
        if (base_function != SRV_Channel::k_none && !SRV_Channel::is_control_surface(base_function)) {
            return "output is not a control surface";
        }
        const float servo_min = s.value(PlaneProfileServo::Field::MIN);
        const float servo_max = s.value(PlaneProfileServo::Field::MAX);
        const float servo_trim = s.value(PlaneProfileServo::Field::TRIM);
        if (servo_min >= servo_max || servo_trim < servo_min || servo_trim > servo_max) {
            return "bad servo range";
        }
    }

    // the functions the outputs have with this profile
    Bitmask<SRV_Channel::k_nr_aux_servo_functions> assigned;
    for (uint8_t i=0; i<NUM_SERVO_CHANNELS; i++) {
        const PlaneProfileServo *s = p.servo_for(i);
        const float function = s != nullptr ? s->value(PlaneProfileServo::Field::FUNCTION) : servo_state[i].base[function_field];
        if (function > 0 && function < SRV_Channel::k_nr_aux_servo_functions) {
            assigned.set(uint16_t(function));
        }
    }
    const bool elevons = assigned.get(SRV_Channel::k_elevon_left) && assigned.get(SRV_Channel::k_elevon_right);
    const bool vtail = assigned.get(SRV_Channel::k_vtail_left) && assigned.get(SRV_Channel::k_vtail_right);
    const bool dspoilers = assigned.get(SRV_Channel::k_dspoilerLeft1) && assigned.get(SRV_Channel::k_dspoilerRight1);
    const bool flaperons = assigned.get(SRV_Channel::k_flaperon_left) && assigned.get(SRV_Channel::k_flaperon_right);
    if (!assigned.get(SRV_Channel::k_aileron) && !flaperons && !elevons && !dspoilers) {
        return "no roll surface";
    }
    if (!assigned.get(SRV_Channel::k_elevator) && !elevons && !vtail && !dspoilers) {
        return "no pitch surface";
    }
    return nullptr;
}

bool PlaneProfiles::pre_arm_check(char *failure, uint8_t failure_len) const
{
    if (!initialised) {
        return true;
    }
    for (uint8_t i=1; i<=AP_PLANE_PROFILES_NUM; i++) {
        const char *problem = check(i);
        if (problem != nullptr) {
            hal.util->snprintf(failure, failure_len, "Profile %u: %s", unsigned(i), problem);
            return false;
        }
    }
    return true;
}

/*
  write the servo setup of the profile in use to the SERVOn
  parameters, in memory only
 */
void PlaneProfiles::update_servos()
{
    const PlaneProfile *p = current == 0 ? nullptr : &profile[current-1];
    bool function_changed = false;
    bool any_changed = false;
    const bool blend = blend_progress < 1;
    for (uint8_t i=0; i<NUM_SERVO_CHANNELS; i++) {
        ServoState &s = servo_state[i];
        const PlaneProfileServo *slot = p != nullptr ? p->servo_for(i) : nullptr;
        any_changed |= slot != nullptr;
        for (uint8_t f=0; f<uint8_t(PlaneProfileServo::Field::NUM_FIELDS); f++) {
            if (s.param[f] == nullptr) {
                continue;
            }
            // as for the other values, what the user sets is the base value
            const float now = s.param[f]->cast_to_float(s.type[f]);
            if (!is_equal(now, s.applied[f])) {
                s.base[f] = now;
            }
            const float value = slot != nullptr ? slot->value(PlaneProfileServo::Field(f)) : s.base[f];
            if (!is_equal(value, now)) {
                s.param[f]->set_float(value, s.type[f]);
                function_changed |= f == uint8_t(PlaneProfileServo::Field::FUNCTION);
                if (blend) {
                    // this output jumps to its new setup, blend_outputs()
                    // takes the jump out
                    blend_mask |= 1U << i;
                    blend_capture = true;
                }
            }
            s.applied[f] = s.param[f]->cast_to_float(s.type[f]);
        }
    }
    servos_applied = any_changed;
    if (function_changed) {
        SRV_Channels::update_aux_servo_function();
        // an output keeps the scaling of the function it had at
        // startup, give each output the scaling of its new function
        for (uint8_t i=0; i<NUM_SERVO_CHANNELS; i++) {
            const SRV_Channel::Function function = SRV_Channels::channel_function(i);
            switch (function) {
            case SRV_Channel::k_flap:
            case SRV_Channel::k_flap_auto:
            case SRV_Channel::k_airbrake:
                SRV_Channels::set_range(function, 100);
                break;
            default:
                if (SRV_Channel::is_control_surface(function)) {
                    SRV_Channels::set_angle(function, SERVO_MAX);
                }
                break;
            }
        }
    }
}

/*
  The servo setup changes in one step. The step this gives on an
  output is measured on the first output with the new setup, and is
  then taken out over the blend time. The control loops work through
  the new setup from the first moment, so they keep the aircraft on
  its line while the surfaces move to their new positions.
 */
void PlaneProfiles::blend_outputs()
{
    if (!initialised) {
        return;
    }
    if (blend_progress >= 1) {
        blend_mask = 0;
    }
    for (uint8_t i=0; i<NUM_SERVO_CHANNELS; i++) {
        SRV_Channel *c = SRV_Channels::srv_channel(i);
        if (c == nullptr) {
            continue;
        }
        if (blend_mask & (1U << i)) {
            if (!SRV_Channel::is_control_surface(c->get_function())) {
                // nothing calculates this output any more
                blend_mask &= ~(1U << i);
            } else {
                if (blend_capture) {
                    blend_offset[i] = int16_t(last_pwm[i]) - int16_t(c->get_output_pwm());
                }
                c->offset_output_pwm(blend_offset[i] * (1 - blend_progress));
            }
        }
        last_pwm[i] = c->get_output_pwm();
    }
    if (blend_capture) {
        blend_capture = false;
        transfer_integrators();
    }
}

// blend the outputs which the mixer parameters act on
void PlaneProfiles::blend_mixed_outputs()
{
    for (uint8_t i=0; i<NUM_SERVO_CHANNELS; i++) {
        switch (SRV_Channels::channel_function(i)) {
        case SRV_Channel::k_elevon_left:
        case SRV_Channel::k_elevon_right:
        case SRV_Channel::k_vtail_left:
        case SRV_Channel::k_vtail_right:
        case SRV_Channel::k_dspoilerLeft1:
        case SRV_Channel::k_dspoilerLeft2:
        case SRV_Channel::k_dspoilerRight1:
        case SRV_Channel::k_dspoilerRight2:
            blend_mask |= 1U << i;
            blend_capture = true;
            break;
        default:
            break;
        }
    }
}

/*
  Give the rate controller integrators the part of the output steps
  which a roll, pitch or yaw demand can produce in the new servo
  setup. A servo centre or a surface power which differs between the
  two setups then goes to the integrators in one step, where the
  aircraft would otherwise be disturbed until they had found it. What
  the three demands can not produce, a flap which becomes a flaperon
  for example, stays in the offsets and is blended out.
 */
void PlaneProfiles::transfer_integrators()
{
    const float mix = plane.g.mixing_gain.get();
    Vector3f sensitivity[NUM_SERVO_CHANNELS];
    float pwm_scale[NUM_SERVO_CHANNELS];
    Matrix3f A;
    Vector3f b;
    A.zero();
    for (uint8_t i=0; i<NUM_SERVO_CHANNELS; i++) {
        if ((blend_mask & (1U << i)) == 0) {
            continue;
        }
        const SRV_Channel *c = SRV_Channels::srv_channel(i);
        // the share of the roll, pitch and yaw demands in this output
        Vector3f s;
        switch (c->get_function()) {
        case SRV_Channel::k_aileron:
        case SRV_Channel::k_flaperon_left:
        case SRV_Channel::k_flaperon_right:
            s.x = 1;
            break;
        case SRV_Channel::k_elevator:
            s.y = 1;
            break;
        case SRV_Channel::k_rudder:
            s.z = 1;
            break;
        case SRV_Channel::k_elevon_left:
            s.x = -mix;
            s.y = mix;
            break;
        case SRV_Channel::k_elevon_right:
            s.x = mix;
            s.y = mix;
            break;
        case SRV_Channel::k_vtail_left:
            s.y = mix;
            s.z = mix;
            break;
        case SRV_Channel::k_vtail_right:
            s.y = mix;
            s.z = -mix;
            break;
        default:
            break;
        }
        // PWM for each unit of demand
        pwm_scale[i] = (c->get_output_max() - c->get_output_min()) * 0.5 / SERVO_MAX;
        if (c->get_reversed()) {
            pwm_scale[i] = -pwm_scale[i];
        }
        sensitivity[i] = s;
        if (is_zero(pwm_scale[i])) {
            continue;
        }
        for (uint8_t row=0; row<3; row++) {
            for (uint8_t col=0; col<3; col++) {
                A[row][col] += s[row] * s[col];
            }
        }
        b += s * (blend_offset[i] / pwm_scale[i]);
    }
    // an axis without an output in the change gets no correction
    const float small = 1.0e-3;
    A.a.x += small;
    A.b.y += small;
    A.c.z += small;
    Matrix3f inverse;
    if (!A.inverse(inverse)) {
        return;
    }
    Vector3f change = inverse * b;
    change.x = constrain_float(change.x, -SERVO_MAX, SERVO_MAX);
    change.y = constrain_float(change.y, -SERVO_MAX, SERVO_MAX);
    change.z = constrain_float(change.z, -SERVO_MAX, SERVO_MAX);
    plane.rollController.adjust_integrator(change.x);
    plane.pitchController.adjust_integrator(change.y);
    plane.yawController.adjust_integrator(change.z);
    for (uint8_t i=0; i<NUM_SERVO_CHANNELS; i++) {
        if (blend_mask & (1U << i)) {
            blend_offset[i] -= pwm_scale[i] * (sensitivity[i] * change);
        }
    }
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
    if (plane.autotuning ||
        (tuning_param != nullptr && !is_zero(tuning_param->cast_to_float(tuning_type)))) {
        // transmitter tuning saves the gains too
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
        // the base parameter set
        switch_selection = 0;
        break;
    case RC_Channel::AuxSwitchPos::MIDDLE:
        switch_selection = 1;
        break;
    case RC_Channel::AuxSwitchPos::HIGH:
        switch_selection = 2;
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

/*
  A profile changes the surfaces and gains under the pilot. That has
  to wait while the aircraft is not under control, or while the
  selection can not be trusted
 */
bool PlaneProfiles::must_wait(Reason reason) const
{
    if (!plane.arming.is_armed()) {
        return false;
    }
    if (!plane.ahrs.healthy()) {
        return true;
    }
#if MODE_FBWX_ENABLED
    if (plane.control_mode == &plane.mode_fbwx && plane.mode_fbwx.departed()) {
        return true;
    }
#endif
    if (plane.failsafe.rc_failsafe && reason != Reason::AUTO) {
        // the switches are not being read
        return true;
    }
    return false;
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
    rejected = -1;
    gcs().send_text(MAV_SEVERITY_INFO, "Profile %u", unsigned(current));
    write_log(previous, current, reason, Result::TAKEN);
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
    if (number == current) {
        rejected = -1;
        waiting = -1;
    } else if (rejected != number) {
        const char *problem = check(number);
        const uint32_t now_ms = AP_HAL::millis();
        if (problem != nullptr) {
            // refuse a profile the aircraft can not be flown with,
            // and say so once
            rejected = number;
            waiting = -1;
            gcs().send_text(MAV_SEVERITY_WARNING, "Profile %u refused: %s", unsigned(number), problem);
            write_log(current, number, reason, Result::REFUSED);
        } else if (!must_wait(reason)) {
            waiting = -1;
            start_blend(number, reason);
        } else if (waiting != number) {
            waiting = number;
            waiting_start_ms = now_ms;
            gcs().send_text(MAV_SEVERITY_WARNING, "Profile %u waiting", unsigned(number));
        } else if (now_ms - waiting_start_ms > 5000) {
            // give up, the profile has to be selected again
            rejected = number;
            waiting = -1;
            gcs().send_text(MAV_SEVERITY_WARNING, "Profile %u dropped", unsigned(number));
            write_log(current, number, reason, Result::DROPPED);
        }
    }

    update_servos();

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
        if (targets[i].group == PlaneProfile::Use::MIXER) {
            // the mixer is part of the servo setup and changes with
            // it in one step, which blend_outputs() takes out
            value = goal(i);
            if (blend_progress < 1 && !is_equal(value, s.applied)) {
                blend_mixed_outputs();
            }
        } else if (targets[i].item == PlaneProfile::Item::OPTIONS) {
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

void PlaneProfiles::write_log(uint8_t from, uint8_t to, Reason reason, Result result) const
{
#if HAL_LOGGING_ENABLED
    // @LoggerMessage: PRF
    // @Description: Flight profile changes
    // @Field: TimeUS: Time since system startup
    // @Field: From: profile which was in use
    // @Field: To: profile asked for
    // @Field: Rsn: reason for the change, 0 startup, 1 profile switch, 2 flight mode switch, 3 automatic mode, 4 tuning
    // @Field: Ok: 1 if the profile was taken into use, 0 if it was refused, 2 if it was dropped after waiting for the aircraft to be under control
    AP::logger().Write("PRF", "TimeUS,From,To,Rsn,Ok", "QBBBB",
                       AP_HAL::micros64(), from, to, uint8_t(reason), uint8_t(result));
#endif
}

#endif  // AP_PLANE_PROFILES_ENABLED
