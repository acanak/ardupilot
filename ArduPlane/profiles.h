#pragma once

#include "config.h"

#if AP_PLANE_PROFILES_ENABLED

#include <AP_Param/AP_Param.h>
#include <RC_Channel/RC_Channel.h>

#include <SRV_Channel/SRV_Channel.h>

#ifndef AP_PLANE_PROFILES_NUM
#define AP_PLANE_PROFILES_NUM 3
#endif

// servo outputs a profile can set up in its own way
#define AP_PLANE_PROFILE_SERVOS 16

/*
  one servo output of a profile, replacing the SERVOn parameters of
  that output
 */
class PlaneProfileServo {
public:
    PlaneProfileServo();

    CLASS_NO_COPY(PlaneProfileServo);

    static const struct AP_Param::GroupInfo var_info[];

    // the SERVOn parameters a profile replaces
    enum class Field : uint8_t {
        FUNCTION,
        MIN,
        MAX,
        TRIM,
        REVERSED,
        NUM_FIELDS
    };

    // output number from 1, zero for a slot which is not used
    uint8_t channel() const { return MAX(chan.get(), 0); }

    float value(Field field) const;

private:
    AP_Int8 chan;
    AP_Int16 function;
    AP_Int16 servo_min;
    AP_Int16 servo_max;
    AP_Int16 servo_trim;
    AP_Int8 reversed;
};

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
        SERVOS     = (1U << 0),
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

    // the slot which sets up an output, nullptr if this profile leaves it alone
    const PlaneProfileServo *servo_for(uint8_t channel) const;

    const PlaneProfileServo &get_servo(uint8_t slot) const { return servo[slot]; }

private:
    AP_Int16 use;
    PlaneProfileServo servo[AP_PLANE_PROFILE_SERVOS];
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

    // true if the profile in use has changed the setup of a servo output
    bool servos_changed() const { return servos_applied; }

    // move the servo outputs smoothly from the old setup to the new
    // one, called after the outputs have been calculated
    void blend_outputs();

    // check every profile which is set up, for the arming checks
    bool pre_arm_check(char *failure, uint8_t failure_len) const;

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

    struct ServoState {
        AP_Param *param[uint8_t(PlaneProfileServo::Field::NUM_FIELDS)];
        enum ap_var_type type[uint8_t(PlaneProfileServo::Field::NUM_FIELDS)];
        float base[uint8_t(PlaneProfileServo::Field::NUM_FIELDS)];
        float applied[uint8_t(PlaneProfileServo::Field::NUM_FIELDS)];
    };
    ServoState *servo_state;
    bool servos_applied;

    // outputs which are moving from the old servo setup to the new
    // one, and how far the old output was from the new one
    uint32_t blend_mask;
    bool blend_capture;
    int16_t blend_offset[NUM_SERVO_CHANNELS];
    uint16_t last_pwm[NUM_SERVO_CHANNELS];
    int8_t rejected = -1;

    // a profile change which waits for the aircraft to be under control
    int8_t waiting = -1;
    uint32_t waiting_start_ms;

    // transmitter tuning selection, which saves the gains it changes
    AP_Param *tuning_param;
    enum ap_var_type tuning_type;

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
    enum class Result : uint8_t {
        REFUSED = 0,
        TAKEN   = 1,
        DROPPED = 2,
    };
    void write_log(uint8_t from, uint8_t to, Reason reason, Result result) const;
    bool must_wait(Reason reason) const;
    void update_servos();
    void transfer_integrators();
    void blend_mixed_outputs();
    const char *check(uint8_t number) const;
};

#endif  // AP_PLANE_PROFILES_ENABLED
