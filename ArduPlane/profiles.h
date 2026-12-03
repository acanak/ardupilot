#pragma once

#include "config.h"

#if AP_PLANE_PROFILES_ENABLED

#include <AP_Param/AP_Param.h>
#include <RC_Channel/RC_Channel.h>

#ifndef AP_PLANE_PROFILES_NUM
#define AP_PLANE_PROFILES_NUM 3
#endif

/*
  one flight profile: a set of values which replace the base
  parameters while the profile is active
 */
class PlaneProfile {
public:
    PlaneProfile();

    CLASS_NO_COPY(PlaneProfile);

    static const struct AP_Param::GroupInfo var_info[];

    // groups of values a profile can take over, PRFn_USE bitmask
    enum class Use : uint16_t {
        TUNE       = (1U << 1),
        RATES      = (1U << 2),
        LIMITS     = (1U << 3),
        FBWX_GAINS = (1U << 4),
        MIXER      = (1U << 5),
        TVC        = (1U << 6),
    };

    bool uses(Use group) const { return (uint16_t(use.get()) & uint16_t(group)) != 0; }

    // the values of a profile, in the order of the item table
    enum class Item : uint8_t {
        RLL_P, RLL_I, RLL_D, RLL_FF, RLL_IMAX,
        PIT_P, PIT_I, PIT_D, PIT_FF, PIT_IMAX,
        YAW_P, YAW_I, YAW_D, YAW_FF, YAW_IMAX,
        RLL_RATE, PIT_RATE, YAW_RATE,
        EXPO_R, EXPO_P, EXPO_Y,
        G_MAX, G_MIN, AOA_MAX, AOA_MIN, OPTIONS, XOVER_SPD, RAD_SPD,
        NZ_P, NZ_I, SSA_P, AOA_P, KE_GAIN, HOLD_TC,
        MIX_GAIN, DSP_RUDRT,
        TVC_GAIN, TVC_SPD,
        NUM_ITEMS
    };

    float value(Item item) const { return values[uint8_t(item)].get(); }

private:
    AP_Int16 use;
    AP_Float values[uint8_t(Item::NUM_ITEMS)];
};

/*
  flight profiles: selection, and the blend from one profile to the
  next. Profile 0 is the base parameter set.
 */
class PlaneProfiles {
public:
    PlaneProfiles();

    CLASS_NO_COPY(PlaneProfiles);

    static const struct AP_Param::GroupInfo var_info[];

    void init();

    // called at the main loop rate, before the flight mode runs
    void update();

    // profile switch on an RC channel, or from the ground station
    void switch_changed(RC_Channel::AuxSwitchPos pos);

    // the flight mode switch moved to a new position
    void mode_switch_changed(uint8_t position);

    bool enabled() const { return enable.get() > 0; }

    // profile now in use, 0 is the base parameter set
    uint8_t active() const { return current; }

    // true while the values move from one profile to the next
    bool blending() const { return blend_progress < 1; }

    enum class Reason : uint8_t {
        STARTUP = 0,
        SWITCH  = 1,
        MODE    = 2,
        AUTO    = 3,
        TUNING  = 4,
    };

private:
    AP_Int8 enable;
    AP_Int8 default_profile;
    AP_Int8 auto_profile;
    AP_Float blend_time;
    AP_Int8 mode_profile[6];
    PlaneProfile profile[AP_PLANE_PROFILES_NUM];

    // a base parameter a profile value is written to
    struct Target {
        PlaneProfile::Item item;
        PlaneProfile::Use group;
        const char *name;
    };
    static const Target targets[];

    struct TargetState {
        AP_Param *param;
        enum ap_var_type type;
        float base;     // value of the parameter without any profile
        float from;     // value when the current blend started
        float applied;  // value last written
    };
    TargetState *state;

    uint8_t current;
    float blend_progress = 1;
    uint32_t blend_start_ms;
    int8_t switch_selection = -1;
    int8_t mode_selection = -1;
    bool initialised;

    uint8_t wanted(Reason &reason) const;
    bool valid(int8_t number) const { return number >= 0 && number <= AP_PLANE_PROFILES_NUM; }
    float goal(uint8_t target) const;
    void start_blend(uint8_t number, Reason reason);
    void write_log(uint8_t from, uint8_t to, Reason reason) const;
};

#endif  // AP_PLANE_PROFILES_ENABLED
