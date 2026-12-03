#include "mode.h"
#include "Plane.h"

#if MODE_FBWX_ENABLED

/*
  mode FBWX parameters
 */
const AP_Param::GroupInfo ModeFBWX::var_info[] = {
    // @Param: RLL_RATE
    // @DisplayName: FBWX maximum roll rate
    // @Description: Roll rate demanded at full roll stick deflection in FBWX mode
    // @Units: deg/s
    // @Range: 10 720
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("RLL_RATE", 1, ModeFBWX, roll_rate_max, 180),

    // @Param: PIT_RATE
    // @DisplayName: FBWX maximum pitch rate
    // @Description: Pitch rate demanded at full pitch stick deflection in FBWX mode
    // @Units: deg/s
    // @Range: 10 360
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("PIT_RATE", 2, ModeFBWX, pitch_rate_max, 120),

    // @Param: YAW_RATE
    // @DisplayName: FBWX maximum yaw rate
    // @Description: Yaw rate demanded at full rudder stick deflection in FBWX mode. Yaw rate control is only used when a yaw surface is available and YAW_RATE_ENABLE is set. If this is zero or yaw rate control is not available then the rudder stick is added to the output of the yaw damper.
    // @Units: deg/s
    // @Range: 0 180
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("YAW_RATE", 3, ModeFBWX, yaw_rate_max, 60),

    // @Param: HOLD_TC
    // @DisplayName: FBWX attitude hold limit
    // @Description: Limit on the attitude error that can build up on an axis, expressed as the time it would take to fly out that error at the maximum rate for the axis. Larger values hold the commanded attitude more firmly when the control surfaces saturate, at the cost of a larger overshoot when they recover.
    // @Units: s
    // @Range: 0.05 1.0
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("HOLD_TC", 4, ModeFBWX, hold_time_const, 0.2),

    // @Param: G_MAX
    // @DisplayName: FBWX maximum load factor
    // @Description: Load factor demanded at full aft pitch stick when the pitch stick is demanding load factor
    // @Range: 1.5 12
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("G_MAX", 5, ModeFBWX, g_max, 4),

    // @Param: G_MIN
    // @DisplayName: FBWX minimum load factor
    // @Description: Load factor demanded at full forward pitch stick when the pitch stick is demanding load factor
    // @Range: -8 0.5
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("G_MIN", 6, ModeFBWX, g_min, -2),

    // @Param: XOVER_SPD
    // @DisplayName: FBWX crossover airspeed
    // @Description: Equivalent airspeed about which the pitch stick changes from demanding pitch rate to demanding load factor. The pitch stick demands pitch rate below 80% of this speed, load factor above 120% of it and a blend of the two in between. A value of zero uses 1.5 times AIRSPEED_MIN. A negative value disables load factor demand.
    // @Units: m/s
    // @Range: -1 100
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("XOVER_SPD", 7, ModeFBWX, crossover_speed, 0),

    // @Param: NZ_P
    // @DisplayName: FBWX load factor proportional gain
    // @Description: Pitch rate demanded per g of load factor error. This is added to the pitch rate calculated from airspeed for the demanded load factor.
    // @Range: 0 60
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("NZ_P", 8, ModeFBWX, nz_p, 10),

    // @Param: NZ_I
    // @DisplayName: FBWX load factor integral gain
    // @Description: Rate of change of pitch rate demand per g of load factor error
    // @Range: 0 120
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("NZ_I", 9, ModeFBWX, nz_i, 20),

    // @Param: TCOMP_ANG
    // @DisplayName: FBWX turn compensation bank angle
    // @Description: With the pitch stick neutral the load factor is increased with bank angle to hold altitude in a turn, up to this bank angle. Beyond it the compensation reduces, reaching zero at 90 degrees of bank. A value of zero disables turn compensation.
    // @Units: deg
    // @Range: 0 75
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("TCOMP_ANG", 10, ModeFBWX, turn_comp_angle, 60),

    // @Param: AOA_PIN
    // @DisplayName: FBWX angle of attack sensor pin
    // @Description: Analog input pin for an angle of attack vane. The AHRS estimate of angle of attack is used if this is -1.
    // @Values: -1:Disabled
    // @Range: -1 127
    // @User: Standard
    AP_GROUPINFO("AOA_PIN", 11, ModeFBWX, air_data.aoa.pin, -1),

    // @Param: AOA_VZERO
    // @DisplayName: FBWX angle of attack sensor zero voltage
    // @Description: Voltage from the angle of attack vane at zero angle of attack
    // @Units: V
    // @Range: 0 6.6
    // @Increment: 0.01
    // @User: Standard
    AP_GROUPINFO("AOA_VZERO", 12, ModeFBWX, air_data.aoa.volts_zero, 2.5),

    // @Param: AOA_SCALE
    // @DisplayName: FBWX angle of attack sensor scale
    // @Description: Change in angle of attack per volt from the angle of attack vane. Negative if the voltage falls as the nose rises relative to the airflow.
    // @Units: deg/V
    // @Range: -200 200
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("AOA_SCALE", 13, ModeFBWX, air_data.aoa.scale, 20),

    // @Param: SSA_PIN
    // @DisplayName: FBWX sideslip sensor pin
    // @Description: Analog input pin for a sideslip vane. The AHRS estimate of sideslip is used if this is -1.
    // @Values: -1:Disabled
    // @Range: -1 127
    // @User: Standard
    AP_GROUPINFO("SSA_PIN", 14, ModeFBWX, air_data.ssa.pin, -1),

    // @Param: SSA_VZERO
    // @DisplayName: FBWX sideslip sensor zero voltage
    // @Description: Voltage from the sideslip vane at zero sideslip
    // @Units: V
    // @Range: 0 6.6
    // @Increment: 0.01
    // @User: Standard
    AP_GROUPINFO("SSA_VZERO", 15, ModeFBWX, air_data.ssa.volts_zero, 2.5),

    // @Param: SSA_SCALE
    // @DisplayName: FBWX sideslip sensor scale
    // @Description: Change in sideslip per volt from the sideslip vane. Sideslip is positive with the airflow coming from the right. Negative if the voltage falls as sideslip increases.
    // @Units: deg/V
    // @Range: -200 200
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("SSA_SCALE", 16, ModeFBWX, air_data.ssa.scale, 20),

    // @Param: SSA_MAX
    // @DisplayName: FBWX maximum sideslip
    // @Description: Sideslip demanded at full rudder stick deflection. Sideslip is only demanded when the rudder is under yaw rate control, which needs a yaw surface, YAW_RATE_ENABLE set and FBWX_YAW_RATE above zero. A value of zero gives yaw rate demand from the rudder stick at all airspeeds.
    // @Units: deg
    // @Range: 0 45
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("SSA_MAX", 17, ModeFBWX, ssa_max, 15),

    // @Param: SSA_P
    // @DisplayName: FBWX sideslip proportional gain
    // @Description: Yaw rate demanded per degree of sideslip error. This is added to the yaw rate that keeps sideslip constant.
    // @Range: 0 10
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("SSA_P", 18, ModeFBWX, ssa_p, 2),

    // @Param: KE_GAIN
    // @DisplayName: FBWX knife edge gain
    // @Description: When banked beyond FBWX_TCOMP_ANG the wing cannot hold the flight path, so sideslip is demanded to hold it with the side force from the fuselage. This is the rate of change of that sideslip demand per m/s/s of vertical acceleration. A value of zero disables it.
    // @Range: 0 20
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("KE_GAIN", 19, ModeFBWX, knife_edge_gain, 3),

    // @Param: AOA_MAX
    // @DisplayName: FBWX maximum angle of attack
    // @Description: Angle of attack limit. The pitch rate demand is reduced as angle of attack approaches this limit, whatever the pitch stick position, and roll rate and sideslip demand are reduced close to it. Set this a few degrees below the stall angle of attack. The limits are only applied when an angle of attack sensor is fitted and healthy. Setting this at or below FBWX_AOA_MIN disables the angle of attack limits.
    // @Units: deg
    // @Range: -10 60
    // @Increment: 0.5
    // @User: Standard
    AP_GROUPINFO("AOA_MAX", 20, ModeFBWX, aoa_max, 12),

    // @Param: AOA_MIN
    // @DisplayName: FBWX minimum angle of attack
    // @Description: Negative angle of attack limit, for forward stick and inverted flight. Set this a few degrees above the negative stall angle of attack.
    // @Units: deg
    // @Range: -60 10
    // @Increment: 0.5
    // @User: Standard
    AP_GROUPINFO("AOA_MIN", 21, ModeFBWX, aoa_min, -8),

    // @Param: AOA_SHOW
    // @DisplayName: FBWX show sub-mode angle of attack
    // @Description: Angle of attack limit used in place of FBWX_AOA_MAX while the show sub-mode is selected with the FBWX_SHOW_CH channel, for high angle of attack manoeuvres. The departure recovery limits move with it.
    // @Units: deg
    // @Range: -10 90
    // @Increment: 0.5
    // @User: Standard
    AP_GROUPINFO("AOA_SHOW", 22, ModeFBWX, aoa_show, 25),

    // @Param: SHOW_CH
    // @DisplayName: FBWX show sub-mode channel
    // @Description: RC input channel which selects the show sub-mode when its PWM is above 1800. Zero disables the show sub-mode.
    // @Range: 0 16
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("SHOW_CH", 23, ModeFBWX, show_channel, 0),

    // @Param: AOA_P
    // @DisplayName: FBWX angle of attack limit gain
    // @Description: Pitch rate allowed per degree of angle of attack margin. With a larger value the pitch rate is reduced later and more sharply as angle of attack approaches a limit.
    // @Range: 0.5 20
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("AOA_P", 24, ModeFBWX, aoa_p, 4),

    // @Param: OPTIONS
    // @DisplayName: FBWX options
    // @Description: Optional behaviour. LowSpeedThrottle raises the throttle towards full as airspeed falls from 115% of AIRSPEED_MIN to AIRSPEED_MIN, unless the throttle stick is at idle. Overspeed reduces the throttle towards idle as airspeed rises from AIRSPEED_MAX to 110% of AIRSPEED_MAX and adds up to 1g of load factor towards the horizon. AHRSFailsafe changes to FBWA mode if the attitude estimate has been unhealthy for two seconds. AxialRoll holds the pitch and yaw attitude while the roll stick demands a fast roll and the pitch and rudder sticks are neutral, so that the aircraft rolls about its own axis. That loses less height in a roll flown with the roll stick alone, but a wing set at an angle to the fuselage then pushes the aircraft off its line when inverted, so it suits aircraft with a symmetrical wing at zero incidence. Without it the neutral pitch stick holds the flight path with load factor throughout the roll.
    // @Bitmask: 0:LowSpeedThrottle,1:Overspeed,2:AHRSFailsafe,3:AxialRoll
    // @User: Standard
    AP_GROUPINFO("OPTIONS", 25, ModeFBWX, options, 7),

    // @Param: TVC_GAIN
    // @DisplayName: FBWX thrust vectoring gain
    // @Description: Deflection of the thrust vectoring nozzles as a proportion of the control surface deflection for the same axis. Nozzles are the outputs with the ThrustVectorPitch and ThrustVectorYaw functions, or the ThrustVectorLeft and ThrustVectorRight pair which give pitch when moved together and roll when moved apart. A value of zero keeps the nozzles centred.
    // @Range: 0 4
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("TVC_GAIN", 26, ModeFBWX, tvc_gain, 1),

    // @Param: TVC_SPD
    // @DisplayName: FBWX thrust vectoring airspeed
    // @Description: Equivalent airspeed up to which the thrust vectoring nozzles are fully used. Above it their deflection is reduced, reaching zero at twice this airspeed, so that at high speed the control surfaces do the work. A value of zero uses the nozzles at all airspeeds.
    // @Units: m/s
    // @Range: 0 100
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("TVC_SPD", 27, ModeFBWX, tvc_speed, 0),

    // @Param: RAD_SPD
    // @DisplayName: FBWX constant radius airspeed
    // @Description: When this is above zero the pitch stick demands the radius of the flight path rather than load factor, so that a loop flown with a fixed stick position stays round as the airspeed changes. The load factor added by the stick is scaled with the square of airspeed, and this is the equivalent airspeed at which full stick gives FBWX_G_MAX or FBWX_G_MIN. Below this airspeed full stick gives less load factor, above it the limits are reached with less stick. A value of zero gives a load factor demand which does not depend on airspeed.
    // @Units: m/s
    // @Range: 0 100
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("RAD_SPD", 28, ModeFBWX, radius_speed, 0),

    AP_GROUPEND
};

ModeFBWX::ModeFBWX() :
    Mode()
{
    AP_Param::setup_object_defaults(this, var_info);
}

/*
  true if both of a pair of output functions are assigned
 */
static bool pair_assigned(SRV_Channel::Function left, SRV_Channel::Function right)
{
    return SRV_Channels::function_assigned(left) && SRV_Channels::function_assigned(right);
}

/*
  work out which control axes have a surface assigned. The mode
  commands the k_aileron, k_elevator and k_rudder functions; the
  mixers in servos.cpp spread those over the configured surfaces
 */
void ModeFBWX::update_surfaces()
{
    const bool elevons = pair_assigned(SRV_Channel::k_elevon_left, SRV_Channel::k_elevon_right);
    const bool vtail = pair_assigned(SRV_Channel::k_vtail_left, SRV_Channel::k_vtail_right);
    const bool dspoilers = pair_assigned(SRV_Channel::k_dspoilerLeft1, SRV_Channel::k_dspoilerRight1);

    surfaces.roll = SRV_Channels::function_assigned(SRV_Channel::k_aileron) ||
                    pair_assigned(SRV_Channel::k_flaperon_left, SRV_Channel::k_flaperon_right) ||
                    elevons ||
                    dspoilers;

    surfaces.pitch = SRV_Channels::function_assigned(SRV_Channel::k_elevator) ||
                     elevons ||
                     vtail ||
                     dspoilers;

    surfaces.yaw = SRV_Channels::function_assigned(SRV_Channel::k_rudder) ||
                   vtail ||
                   dspoilers;

    surfaces.elevons = elevons;
    surfaces.vtail = vtail;
    surfaces.nozzle = SRV_Channels::function_assigned(SRV_Channel::k_thrust_vector_pitch) ||
                      SRV_Channels::function_assigned(SRV_Channel::k_thrust_vector_yaw);
    surfaces.nozzle_pair = pair_assigned(SRV_Channel::k_thrust_vector_left, SRV_Channel::k_thrust_vector_right);
}

/*
  Keep pitch authority on surfaces which serve two axes. The elevon
  and vtail mixers add the two demands and clip the sum, so a large
  roll or yaw demand takes deflection away from pitch. Here the roll
  demand on elevons and the yaw demand on a vtail are cut back to
  what pitch leaves free, and the integrator of the axis which was
  cut back is bled off so it does not wind up.

  The demands are the scaled outputs for the aileron, elevator and
  rudder functions, -4500 to 4500.
 */
void ModeFBWX::allocate(float &roll_out, float pitch_out, float &yaw_out)
{
    if (!is_positive(plane.g.mixing_gain)) {
        return;
    }
    // the mixers saturate an output at this sum of the two demands
    const float limit = SERVO_MAX / plane.g.mixing_gain;
    const float room = MAX(limit - fabsf(pitch_out), 0);

    if (surfaces.elevons && fabsf(roll_out) > room) {
        roll_out = constrain_float(roll_out, -room, room);
        plane.rollController.decay_I();
        flags |= uint16_t(Flag::ALLOCATION);
    }
    if (surfaces.vtail && fabsf(yaw_out) > room) {
        yaw_out = constrain_float(yaw_out, -room, room);
        plane.yawController.decay_I();
        flags |= uint16_t(Flag::ALLOCATION);
    }
}

/*
  Thrust vectoring. The nozzles follow the control surface demand
  for their axis, so they add to the surfaces at all times and carry
  on working when the surfaces lose their grip at low airspeed. A
  pair of nozzles shares pitch and roll, with priority to pitch.
 */
void ModeFBWX::output_thrust_vector(float roll_out, float pitch_out, float yaw_out)
{
    if (!surfaces.nozzle && !surfaces.nozzle_pair) {
        return;
    }
    float gain = MAX(tvc_gain.get(), 0);
    float eas;
    if (is_positive(tvc_speed.get()) && ahrs.airspeed_EAS(eas)) {
        gain *= constrain_float(2 - eas / tvc_speed.get(), 0, 1);
    }
    const float pitch = constrain_float(pitch_out * gain, -SERVO_MAX, SERVO_MAX);
    const float yaw = constrain_float(yaw_out * gain, -SERVO_MAX, SERVO_MAX);
    const float room = SERVO_MAX - fabsf(pitch);
    const float roll = constrain_float(roll_out * gain, -room, room);

    SRV_Channels::set_output_scaled(SRV_Channel::k_thrust_vector_pitch, pitch);
    SRV_Channels::set_output_scaled(SRV_Channel::k_thrust_vector_yaw, yaw);
    // as with elevons, the left nozzle moves in the nose down
    // direction for a roll to the right
    SRV_Channels::set_output_scaled(SRV_Channel::k_thrust_vector_left, pitch - roll);
    SRV_Channels::set_output_scaled(SRV_Channel::k_thrust_vector_right, pitch + roll);
}

/*
  centre the nozzles, the other modes do not use them
 */
void ModeFBWX::_exit()
{
    output_thrust_vector(0, 0, 0);
}

/*
  normal load factor at the IMU, positive up
 */
static float measured_load_factor()
{
    return -(AP::ins().get_accel().z - AP::ahrs().get_accel_bias().z) / GRAVITY_MSS;
}

bool ModeFBWX::_enter()
{
    update_surfaces();

    // roll and pitch authority are the minimum requirement. Without a
    // yaw surface the mode runs with the yaw axis features disabled
    if (!surfaces.roll || !surfaces.pitch) {
        gcs().send_text(MAV_SEVERITY_WARNING, "FBWX: no %s control surface",
                        surfaces.roll ? "pitch" : "roll");
        return false;
    }

    IGNORE_RETURN(ahrs.get_quaternion(target_q));
    memset(stick_active_last, 0, sizeof(stick_active_last));
    flags = 0;

    nz.measured = measured_load_factor();
    nz.demand = nz.measured;
    nz.integrator = 0;
    nz.blend = 0;
    nz.accel_xy.zero();

    nz.limited = 0;

    ssa.demand = 0;
    ssa.knife_edge = 0;
    ssa.steep = false;
    roll_hold_rad = ahrs.get_roll_rad();

    envelope.outside_ms = 0;
    envelope.inside_ms = 0;
    envelope.ahrs_healthy_ms = AP_HAL::millis();
    envelope.departed = false;
    envelope.air_data_fault = false;

    return true;
}

/*
  update the angle from the vane if there is one, otherwise from the
  estimate. A vane which has disagreed with a valid estimate for more
  than a second is faulted and the estimate is used instead, until
  the two agree again. Returns false while the vane is faulted
 */
bool ModeFBWX::Vane::update(float estimate_deg, bool estimate_valid, float dt)
{
    const uint32_t now_ms = AP_HAL::millis();

    bool fitted = false;
    if (pin.get() >= 0 && !is_zero(scale.get())) {
        if (source == nullptr) {
            source = hal.analogin->channel(pin.get());
        }
        fitted = source != nullptr && source->set_pin(pin.get());
    }
    if (!fitted) {
        from_sensor = false;
        faulted = false;
        agrees = true;
        angle_deg = estimate_deg;
        sensor_deg = estimate_deg;
        last_agree_ms = now_ms;
        return true;
    }

    const float raw_deg = (source->voltage_average() - volts_zero.get()) * scale.get();

    // vanes are noisy, filter at 10Hz
    sensor_deg += (raw_deg - sensor_deg) * calc_lowpass_alpha_dt(dt, 10);

    agrees = !estimate_valid || fabsf(sensor_deg - estimate_deg) < 15;
    if (agrees) {
        last_agree_ms = now_ms;
    }
    faulted = now_ms - last_agree_ms >= 1000;
    from_sensor = !faulted;
    angle_deg = faulted ? estimate_deg : sensor_deg;

    return !faulted;
}

/*
  update angle of attack and sideslip
 */
void ModeFBWX::update_air_data()
{
    // the AHRS estimate is derived from the velocity and wind
    // estimates, it is only good enough to cross check a sensor with
    // when there is reasonable airspeed
    float eas;
    const bool estimate_valid = ahrs.airspeed_EAS(eas) && eas > plane.aparm.airspeed_min;

    const bool aoa_ok = air_data.aoa.update(ahrs.getAOA(), estimate_valid, plane.G_Dt);
    const bool ssa_ok = air_data.ssa.update(ahrs.getSSA(), estimate_valid, plane.G_Dt);

    if (air_data.aoa.from_sensor) {
        flags |= uint16_t(Flag::AOA_SENSOR);
    }
    if (air_data.ssa.from_sensor) {
        flags |= uint16_t(Flag::SSA_SENSOR);
    }
    const bool fault = !aoa_ok || !ssa_ok;
    if (fault) {
        flags |= uint16_t(Flag::AIR_DATA_FAULT);
    }
    if (fault != envelope.air_data_fault) {
        envelope.air_data_fault = fault;
        if (fault) {
            gcs().send_text(MAV_SEVERITY_WARNING, "FBWX: %s sensor fault, using estimate", aoa_ok ? "sideslip" : "AoA");
        } else {
            gcs().send_text(MAV_SEVERITY_INFO, "FBWX: air data sensors OK");
        }
    }
}

/*
  true if the show sub-mode is selected
 */
bool ModeFBWX::show_selected() const
{
    const RC_Channel *chan = rc().channel(show_channel.get() - 1);
    return show_channel.get() > 0 && chan != nullptr && chan->get_radio_in() > 1800;
}

/*
  Angle of attack limits in degrees. There are none without a healthy
  angle of attack sensor, the AHRS estimate is not accurate enough to
  take pitch authority away from the pilot. A sensor which is far
  from the estimate is not acted on, it takes a second to decide
  that it has failed.
 */
bool ModeFBWX::aoa_limits(float &aoa_min_deg, float &aoa_max_deg) const
{
    float eas;
    if (!air_data.aoa.from_sensor ||
        !air_data.aoa.agrees ||
        !ahrs.airspeed_EAS(eas) ||
        eas < 0.5f * plane.aparm.airspeed_min) {
        // a vane needs airflow
        return false;
    }
    aoa_min_deg = aoa_min.get();
    aoa_max_deg = show_selected() ? aoa_show.get() : aoa_max.get();
    return aoa_max_deg > aoa_min_deg;
}

/*
  Apply the envelope limits to the pitch rate demand in deg/s.

  Load factor: the demand is kept below the pitch rate the load
  factor law would ask for at the limit. This matters when the stick
  is demanding pitch rate or pitch attitude is being held.

  Angle of attack: the pitch rate allowed is in proportion to the
  margin left, so angle of attack settles just short of the limit and
  is pushed back if it is beyond it.
 */
float ModeFBWX::limit_pitch_rate(float rate_dps)
{
    const float demand_dps = rate_dps;

    float eas;
    if (ahrs.airspeed_EAS(eas) && eas > plane.aparm.airspeed_min) {
        const float tas = MAX(eas * ahrs.get_EAS2TAS(), 1);
        const float gravity_load = ahrs.cos_pitch() * ahrs.cos_roll();
        const float n_max = MAX(g_max.get(), 1.5f);
        const float n_min = MIN(g_min.get(), 0.5f);
        const float upper_dps = degrees(GRAVITY_MSS / tas) * (n_max - gravity_load) + (n_max - nz.measured) * nz_p.get() + MAX(nz.integrator, 0);
        const float lower_dps = degrees(GRAVITY_MSS / tas) * (n_min - gravity_load) + (n_min - nz.measured) * nz_p.get() + MIN(nz.integrator, 0);
        if (rate_dps > upper_dps || rate_dps < lower_dps) {
            flags |= uint16_t(Flag::G_LIMIT);
            rate_dps = constrain_float(rate_dps, lower_dps, upper_dps);
        }
    }

    float aoa_min_deg, aoa_max_deg;
    if (aoa_limits(aoa_min_deg, aoa_max_deg)) {
        const float aoa_deg = get_aoa_deg();
        const float gain = MAX(aoa_p.get(), 0.5f);
        const float upper_dps = (aoa_max_deg - aoa_deg) * gain;
        const float lower_dps = (aoa_min_deg - aoa_deg) * gain;
        if (rate_dps > upper_dps || rate_dps < lower_dps) {
            flags |= uint16_t(Flag::AOA_LIMIT);
            rate_dps = constrain_float(rate_dps, lower_dps, upper_dps);
        }
    }

    // stop the load factor integrator winding up against the limit
    nz.limited = 0;
    if (rate_dps < demand_dps) {
        nz.limited = 1;
    } else if (rate_dps > demand_dps) {
        nz.limited = -1;
    }

    return rate_dps;
}

/*
  Scale on roll rate and sideslip demand. Rolling or sideslipping
  close to the stall is how a departure starts, so authority is
  reduced over the last 5 degrees of angle of attack margin
 */
float ModeFBWX::lateral_authority() const
{
    float aoa_min_deg, aoa_max_deg;
    if (!aoa_limits(aoa_min_deg, aoa_max_deg)) {
        return 1;
    }
    const float aoa_deg = get_aoa_deg();
    const float margin_deg = MIN(aoa_max_deg - aoa_deg, aoa_deg - aoa_min_deg);
    return constrain_float(0.3f + 0.7f * margin_deg / 5, 0.3f, 1);
}

/*
  Detect a departure from controlled flight, which is angle of attack
  well beyond its limits or sideslip well beyond the largest that can
  be demanded, for 0.3 seconds. It is over when both have been back
  inside for a second.
 */
void ModeFBWX::update_departure()
{
    const uint32_t now_ms = AP_HAL::millis();
    const float margin_deg = 10;

    bool outside = false;
    float aoa_min_deg, aoa_max_deg;
    if (aoa_limits(aoa_min_deg, aoa_max_deg)) {
        const float aoa_deg = get_aoa_deg();
        outside = aoa_deg > aoa_max_deg + margin_deg || aoa_deg < aoa_min_deg - margin_deg;
        float eas;
        if (air_data.ssa.from_sensor && air_data.ssa.agrees && ahrs.airspeed_EAS(eas) && eas > 0.5f * plane.aparm.airspeed_min) {
            outside |= fabsf(get_ssa_deg()) > MAX(ssa_max.get(), 0) + 2 * margin_deg;
        }
    }

    if (!outside) {
        envelope.outside_ms = 0;
        if (envelope.departed && now_ms - envelope.inside_ms > 1000) {
            envelope.departed = false;
            gcs().send_text(MAV_SEVERITY_INFO, "FBWX: recovered");
        }
    } else {
        envelope.inside_ms = now_ms;
        if (envelope.outside_ms == 0) {
            envelope.outside_ms = now_ms;
        }
        if (!envelope.departed && now_ms - envelope.outside_ms > 300) {
            envelope.departed = true;
            gcs().send_text(MAV_SEVERITY_WARNING, "FBWX: departure, recovering");
        }
    }
    if (envelope.departed) {
        flags |= uint16_t(Flag::DEPARTURE);
    }
}

/*
  Pilot throttle with the airspeed protections. The throttle is
  raised when airspeed is low, unless the stick is at idle which is
  taken to mean the pilot wants no thrust, as when landing. It is
  reduced when airspeed is high.
 */
void ModeFBWX::output_throttle()
{
    output_pilot_throttle();

    float eas;
    if (!plane.is_flying() || !ahrs.airspeed_EAS(eas)) {
        return;
    }
    const float throttle = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle);
    float limited = throttle;

    const float speed_min = plane.aparm.airspeed_min;
    if (option_is_set(Option::LOW_SPEED_THROTTLE) && is_positive(speed_min) && is_positive(plane.get_throttle_input())) {
        const float floor = 100 * constrain_float((1.15f * speed_min - eas) / (0.15f * speed_min), 0, 1);
        limited = MAX(limited, floor);
    }
    const float speed_max = plane.aparm.airspeed_max;
    if (option_is_set(Option::OVERSPEED) && is_positive(speed_max)) {
        const float ceiling = 100 * constrain_float((1.1f * speed_max - eas) / (0.1f * speed_max), 0, 1);
        limited = MIN(limited, MAX(ceiling, MIN(throttle, 0)));
    }
    if (!is_equal(limited, throttle)) {
        flags |= uint16_t(Flag::SPEED_PROTECTION);
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, limited);
    }
}

/*
  The load factor demanded with a neutral pitch stick. This holds the
  flight path by keeping the vertical acceleration at zero.

  In a banked turn that needs more load factor. The full amount is
  demanded up to FBWX_TCOMP_ANG of bank, either side of upright or
  inverted. Closer to knife edge the wing cannot hold the flight path
  without excessive load factor, so the demand reduces to reach zero
  at 90 degrees of bank.
 */
float ModeFBWX::neutral_load_factor() const
{
    const float cos_pitch = ahrs.cos_pitch();
    const float cos_roll = ahrs.cos_roll();

    // load factor which gives no pitch rate
    const float gravity_load = cos_pitch * cos_roll;

    // the vertical force the wing has to provide, allowing for the
    // part of the weight carried by the forces along the body X and
    // Y axes
    const float wing_load = 1 - (ahrs.sin_pitch() * nz.accel_xy.x - ahrs.sin_roll() * cos_pitch * nz.accel_xy.y) / GRAVITY_MSS;

    const float cos_comp = cosf(radians(constrain_float(turn_comp_angle.get(), 0, 75)));
    float compensated;
    if (fabsf(cos_roll) >= cos_comp) {
        compensated = wing_load / (cos_roll * MAX(cos_pitch, 0.5f));
    } else {
        compensated = (wing_load / (cos_comp * MAX(cos_pitch, 0.5f))) * (cos_roll / cos_comp);
    }

    // the vertical force cannot be held with the wing at steep pitch
    // angles, fade to demanding no pitch rate
    const float steep = constrain_float((0.7f - cos_pitch) / 0.2f, 0, 1);

    return steep * gravity_load + (1 - steep) * compensated;
}

/*
  Return the pitch rate demand in deg/s for the pitch stick position,
  which is -1 to 1 with aft stick positive.

  At low airspeed the stick demands pitch rate. At high airspeed it
  demands load factor. Between the two the demands are blended, in
  the manner of a C* control law. hold_attitude is set if pitch
  attitude should be held when the returned demand is zero.
 */
float ModeFBWX::pitch_law(float stick, bool &hold_attitude)
{
    const float rate_dem_dps = stick * pitch_rate_max.get();
    const float dt = plane.G_Dt;

    nz.measured += (measured_load_factor() - nz.measured) * calc_lowpass_alpha_dt(dt, 10);

    // slowly varying forces along the body X and Y axes
    const Vector3f accel = AP::ins().get_accel() - ahrs.get_accel_bias();
    nz.accel_xy += (accel.xy() - nz.accel_xy) * calc_lowpass_alpha_dt(dt, 2);

    // work out how much of the demand is load factor
    float crossover = crossover_speed.get();
    if (is_zero(crossover)) {
        crossover = 1.5 * plane.aparm.airspeed_min;
    }
    float eas;
    nz.blend = 0;
    if (is_positive(crossover) && ahrs.airspeed_EAS(eas)) {
        nz.blend = constrain_float((eas - 0.8 * crossover) / (0.4 * crossover), 0, 1);
    }

    if (!is_positive(nz.blend)) {
        nz.demand = nz.measured;
        nz.integrator = 0;
        hold_attitude = true;
        return rate_dem_dps;
    }
    hold_attitude = false;
    flags |= uint16_t(Flag::G_COMMAND);

    const float n_max = MAX(g_max.get(), 1.5f);
    const float n_min = MIN(g_min.get(), 0.5f);

    // full stick always reaches the limit from level flight
    float n_stick = stick * (is_positive(stick) ? (n_max - 1) : (1 - n_min));
    if (is_positive(radius_speed.get())) {
        // the stick demands curvature of the flight path. The load
        // factor for a given radius goes with the square of airspeed
        n_stick *= sq(eas / radius_speed.get());
    }
    float n_dem = neutral_load_factor() + n_stick;
    // above the maximum airspeed add load factor towards the horizon
    // to bring the nose up, the full amount at 110% of the maximum
    const float speed_max = plane.aparm.airspeed_max;
    if (option_is_set(Option::OVERSPEED) && is_positive(speed_max) && eas > speed_max) {
        const float bias = constrain_float((eas - speed_max) / (0.1f * speed_max), 0, 1);
        n_dem += is_negative(ahrs.cos_roll()) ? -bias : bias;
        flags |= uint16_t(Flag::SPEED_PROTECTION);
    }
    if (n_dem >= n_max || n_dem <= n_min) {
        flags |= uint16_t(Flag::G_LIMIT);
    }
    n_dem = constrain_float(n_dem, n_min, n_max);
    nz.demand = n_dem;

    // pitch rate which gives the demanded load factor at this
    // airspeed. The part of the load factor which opposes gravity
    // does not turn the flight path
    const float tas = MAX(eas * ahrs.get_EAS2TAS(), MAX(plane.aparm.airspeed_min, 1));
    const float gravity_load = ahrs.cos_pitch() * ahrs.cos_roll();
    const float ff_dps = degrees(GRAVITY_MSS / tas) * (n_dem - gravity_load);

    const float error = n_dem - nz.measured;

    // don't let the integrator wind up when the elevator is saturated
    const float elevator = SRV_Channels::get_output_scaled(SRV_Channel::k_elevator);
    const bool saturated_pos = elevator >= SERVO_MAX;
    const bool saturated_neg = elevator <= -SERVO_MAX;
    const bool limited_pos = saturated_pos || nz.limited > 0;
    const bool limited_neg = saturated_neg || nz.limited < 0;
    if (!(limited_pos && is_positive(error)) && !(limited_neg && is_negative(error))) {
        nz.integrator += error * nz_i.get() * dt;
    }
    const float imax_dps = 0.5 * pitch_rate_max.get();
    nz.integrator = constrain_float(nz.integrator, -imax_dps, imax_dps);

    float nz_rate_dps = ff_dps + error * nz_p.get() + nz.integrator;
    nz_rate_dps = constrain_float(nz_rate_dps, -pitch_rate_max.get(), pitch_rate_max.get());

    return nz.blend * nz_rate_dps + (1 - nz.blend) * rate_dem_dps;
}

void ModeFBWX::update()
{
#if AP_PLANE_PROFILES_ENABLED
    if (plane.profiles.enabled()) {
        // a flight profile can change the surfaces in flight
        update_surfaces();
    }
#endif
    // the attitude target is maintained in run(), fill in the roll
    // and pitch targets for the GCS and logs
    plane.nav_roll_cd = degrees(target_q.get_euler_roll()) * 100;
    plane.nav_pitch_cd = degrees(target_q.get_euler_pitch()) * 100;

    // the control laws are no use without attitude
    const uint32_t now_ms = AP_HAL::millis();
    if (ahrs.healthy() || !option_is_set(Option::AHRS_FAILSAFE)) {
        envelope.ahrs_healthy_ms = now_ms;
    } else if (now_ms - envelope.ahrs_healthy_ms > 2000) {
        gcs().send_text(MAV_SEVERITY_WARNING, "FBWX: AHRS unhealthy");
        plane.set_mode(plane.mode_fbwa, ModeReason::EKF_FAILSAFE);
    }
}

/*
  true if rudder is under closed loop yaw rate control
 */
bool ModeFBWX::yaw_rate_control() const
{
    return surfaces.yaw && is_positive(yaw_rate_max.get()) && plane.yawController.rate_control_enabled();
}

/*
  Sideslip demand in degrees which holds the flight path when the
  wing cannot. Between FBWX_TCOMP_ANG of bank and knife edge the load
  factor from the wing is reduced, the rest of the vertical force
  needed for zero vertical acceleration is taken from the side force
  on the fuselage, by integrating the error in that side force into a
  sideslip demand.
 */
float ModeFBWX::knife_edge_sideslip(float dt)
{
    const float cos_pitch = ahrs.cos_pitch();
    const float cos_roll = ahrs.cos_roll();
    const float sin_roll = ahrs.sin_roll();
    const float cos_comp = cosf(radians(constrain_float(turn_comp_angle.get(), 0, 75)));

    // how much of the load has been taken off the wing
    const float weight = 1 - fabsf(cos_roll) / cos_comp;

    if (!is_positive(weight) || !is_positive(knife_edge_gain.get()) || cos_pitch < 0.5f || fabsf(sin_roll) < 0.25f) {
        // decay over half a second
        ssa.knife_edge *= 1 - constrain_float(dt / 0.5f, 0, 1);
        return ssa.knife_edge;
    }
    flags |= uint16_t(Flag::KNIFE_EDGE);

    // side force needed for zero vertical acceleration given what
    // the forces along the body X and Z axes provide
    const float accel_z = -nz.measured * GRAVITY_MSS;
    const float accel_y_needed = (-GRAVITY_MSS + ahrs.sin_pitch() * nz.accel_xy.x - cos_roll * cos_pitch * accel_z) / (sin_roll * cos_pitch);

    // positive sideslip gives a force along negative body Y
    const float limit = MAX(ssa_max.get(), 0);
    ssa.knife_edge -= (accel_y_needed - nz.accel_xy.y) * knife_edge_gain.get() * dt;
    ssa.knife_edge = constrain_float(ssa.knife_edge, -limit, limit);

    return ssa.knife_edge;
}

/*
  Return the yaw rate demand in deg/s for the rudder stick position,
  which is -1 to 1 with right rudder positive.

  When there is enough airspeed the stick demands sideslip, with zero
  sideslip for a neutral stick. Otherwise it demands yaw rate.
  stab_roll_rate_dps is the demanded roll rate about the velocity
  vector. hold_attitude is set if yaw attitude should be held when
  the returned demand is zero.
 */
float ModeFBWX::yaw_law(float stick, float stab_roll_rate_dps, bool &hold_attitude)
{
    float eas;
    if (!is_positive(ssa_max.get()) ||
        !ahrs.airspeed_EAS(eas) ||
        eas < plane.aparm.airspeed_min) {
        ssa.demand = 0;
        ssa.knife_edge = 0;
        hold_attitude = true;
        return stick * yaw_rate_max.get();
    }

    // On a steep climb or dive any gravity along the body Y axis
    // curves the flight path sideways. Following that with the nose
    // to keep sideslip at zero is a gravity turn, which on the way up
    // tilts the wings further and takes a loop or a vertical line out
    // of its plane. With a neutral stick hold yaw attitude there
    // instead, the small sideslip which results balances the gravity.
    const float cos_pitch = ahrs.cos_pitch();
    if (cos_pitch < 0.5f) {
        ssa.steep = true;
    } else if (cos_pitch > 0.6f) {
        ssa.steep = false;
    }
    if (ssa.steep && is_zero(stick)) {
        ssa.demand = 0;
        ssa.knife_edge = 0;
        hold_attitude = true;
        return 0;
    }

    hold_attitude = false;
    flags |= uint16_t(Flag::SSA_COMMAND);

    // right rudder puts the nose to the right of the airflow, which
    // is negative sideslip
    const float limit = ssa_max.get() * lateral_authority();
    ssa.demand = constrain_float(-stick * limit + knife_edge_sideslip(plane.G_Dt), -limit, limit);

    // yaw rate which keeps sideslip constant. This comes from the
    // body Y axis equation of motion, v_dot = a_y + g.cos(pitch).sin(roll) - r.u + p.w
    const float tas = MAX(eas * ahrs.get_EAS2TAS(), MAX(plane.aparm.airspeed_min, 1));
    float rate_dps = degrees((nz.accel_xy.y + GRAVITY_MSS * ahrs.cos_pitch() * ahrs.sin_roll()) / tas);

    // rolling about the velocity vector needs a yaw rate in
    // proportion to angle of attack
    rate_dps += stab_roll_rate_dps * sinf(radians(get_aoa_deg()));

    // positive sideslip is reduced by yawing to the right
    rate_dps += (get_ssa_deg() - ssa.demand) * ssa_p.get();

    return constrain_float(rate_dps, -yaw_rate_max.get(), yaw_rate_max.get());
}

void ModeFBWX::run()
{
    const bool use_yaw_rate = yaw_rate_control();

    // maximum rates for each body axis, deg/s
    const Vector3f rate_max_dps {
        MAX(roll_rate_max.get(), 0.0f),
        MAX(pitch_rate_max.get(), 0.0f),
        use_yaw_rate ? yaw_rate_max.get() : 0.0f
    };

    flags = 0;
    update_air_data();
    update_departure();
    output_throttle();
    if (show_selected()) {
        flags |= uint16_t(Flag::SHOW);
    }

    // the roll stick demands roll rate about the velocity vector,
    // which keeps sideslip from building up when rolling at angle of
    // attack. The yaw law provides the yaw rate that goes with it
    float stab_roll_rate_dps = float(plane.roll_in_expo(true) / SERVO_MAX) * rate_max_dps.x * lateral_authority();
    float rudder_stick = plane.rudder_in_expo(true) / SERVO_MAX;
    if (envelope.departed) {
        // no roll or rudder from the pilot until angle of attack and
        // sideslip are back, the pitch limits bring the nose down
        stab_roll_rate_dps = 0;
        rudder_stick = 0;
    }

    // demanded body rates, deg/s
    bool hold_pitch;
    bool hold_yaw = true;
    Vector3f law_rate_dps;
    law_rate_dps.x = stab_roll_rate_dps * cosf(radians(get_aoa_deg()));
    const float pitch_stick = plane.pitch_in_expo(true) / SERVO_MAX;
    law_rate_dps.y = pitch_law(pitch_stick, hold_pitch);
    if (use_yaw_rate) {
        law_rate_dps.z = yaw_law(rudder_stick, stab_roll_rate_dps, hold_yaw);
    }
    if (envelope.departed) {
        // stop the rotation in roll and yaw rather than chase sideslip or an attitude
        law_rate_dps.z = 0;
        hold_yaw = false;
    }

    // In a fast roll the load factor has to follow the bank angle
    // round to hold the flight path, and it lags. Optionally hold the
    // nose on its line instead, the angle between the nose and the
    // flight path then gives lift when upright or inverted and side
    // force on the knife edges. This only works out for a wing with
    // little incidence, which lifts the same either way up. So fade
    // out the pitch and yaw laws
    // as the roll rate demand goes from 15% to 30% of the maximum,
    // and hold attitude on those axes beyond that
    if (option_is_set(Option::AXIAL_ROLL) && is_positive(rate_max_dps.x) && !envelope.departed) {
        const float axial = constrain_float(fabsf(stab_roll_rate_dps) / (0.15f * rate_max_dps.x) - 1, 0, 1);
        if (is_positive(axial) && is_zero(pitch_stick)) {
            law_rate_dps.y *= 1 - axial;
            if (axial >= 1) {
                hold_pitch = true;
                nz.demand = nz.measured;
                nz.integrator = 0;
            }
        }
        if (is_positive(axial) && use_yaw_rate && is_zero(rudder_stick)) {
            law_rate_dps.z *= 1 - axial;
            if (axial >= 1) {
                hold_yaw = true;
                ssa.demand = 0;
                ssa.knife_edge = 0;
            }
        }
    }

    // attitude is held on an axis when its control law allows it and
    // there is no demand
    const bool hold[3] {
        is_zero(law_rate_dps.x) && !envelope.departed,
        hold_pitch && is_zero(law_rate_dps.y),
        hold_yaw && is_zero(law_rate_dps.z)
    };

    Vector3f rate_dem_dps = attitude_hold_rates(law_rate_dps, rate_max_dps, hold);
    rate_dem_dps.y = limit_pitch_rate(rate_dem_dps.y);

    const float speed_scaler = plane.get_speed_scaler();

    float aileron = plane.rollController.get_rate_out(rate_dem_dps.x, speed_scaler);
    const float elevator = plane.pitchController.get_rate_out(rate_dem_dps.y, speed_scaler);

    float rudder;
    if (use_yaw_rate) {
        rudder = plane.yawController.get_rate_out(rate_dem_dps.z, speed_scaler, false);
    } else if (surfaces.yaw) {
        // yaw damper and turn coordination with the rudder stick added
        rudder = plane.calc_nav_yaw_coordinated();
    } else {
        // no yaw surface, only the steering output is of any use
        rudder = plane.rudder_input();
    }
    allocate(aileron, elevator, rudder);

    SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, aileron);
    SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, elevator);
    output_rudder_and_steering(rudder);
    output_thrust_vector(aileron, elevator, use_yaw_rate ? rudder : 0);

    if (use_yaw_rate) {
        flags |= uint16_t(Flag::YAW_RATE_CONTROL);
    }
    for (uint8_t i=0; i<3; i++) {
        if (hold[i]) {
            flags |= uint16_t(Flag::HOLD_ROLL) << i;
        }
    }

#if HAL_LOGGING_ENABLED
    write_log(rate_dem_dps);
#endif
}

/*
  Maintain the attitude target and return the body rates needed to
  track it. An axis which is not held is given its demanded rate
  directly and its attitude target follows the vehicle, an axis which
  is held keeps the attitude it had when the hold started. This is
  the same scheme as ACRO_LOCKING=2

  rate_dem_dps is the demanded body rate, rate_max_dps is the rate at
  full stick. An axis with a rate_max_dps of zero is never held.
 */
Vector3f ModeFBWX::attitude_hold_rates(const Vector3f &rate_dem_dps, const Vector3f &rate_max_dps, const bool hold[3])
{
    const bool stick_active[3] { !hold[0], !hold[1], !hold[2] };

    // integrate the demand into the attitude target
    target_q.rotate_fast(rate_dem_dps * (radians(1.0f) * plane.G_Dt));
    target_q.normalize();

    Quaternion ahrs_q;
    IGNORE_RETURN(ahrs.get_quaternion(ahrs_q));

    if (!plane.is_flying() &&
        is_zero(plane.get_throttle_input()) &&
        !stick_active[0] && !stick_active[1] && !stick_active[2]) {
        // sitting on the ground with neutral sticks and no throttle,
        // don't let an attitude error build up
        target_q = ahrs_q;
    }

    // Holding roll about the body X axis lets the bank angle drift
    // in a climbing or descending turn. Unless the pitch attitude is
    // steep hold the bank angle instead
    const bool hold_bank = hold[0] && !stick_active_last[0] && ahrs.cos_pitch() > 0.5f;
    if (hold_bank) {
        target_q.from_euler(roll_hold_rad, target_q.get_euler_pitch(), target_q.get_euler_yaw());
    }

    // attitude error as a rotation vector in body frame
    Vector3f error_rad;
    (ahrs_q.inverse() * target_q).to_axis_angle(error_rad);

    // Limit the error on each axis. An axis which is not held has
    // its error removed completely, so the target follows the
    // vehicle and the attitude held is the one when the hold starts.
    // An error left on an axis which is not held would also couple
    // into the axes which are.
    const float limit_s = constrain_float(hold_time_const.get(), 0.05f, 1.0f);
    Vector3f limited_rad;
    for (uint8_t i=0; i<3; i++) {
        float limit_rad = radians(rate_max_dps[i]) * limit_s;
        if (stick_active[i] || stick_active_last[i]) {
            limit_rad = 0;
        }
        limited_rad[i] = constrain_float(error_rad[i], -limit_rad, limit_rad);
    }
    target_q.rotate_fast(limited_rad - error_rad);
    target_q.normalize();

    if (!hold_bank || !is_equal(limited_rad.x, error_rad.x)) {
        // not holding bank angle, or the roll error was limited
        roll_hold_rad = target_q.get_euler_roll();
    }

    memcpy(stick_active_last, stick_active, sizeof(stick_active_last));

    // convert the remaining error into a rate demand. There is no
    // yaw time constant so pitch is used
    Vector3f rate_dps {
        degrees(limited_rad.x) / plane.rollController.tau(),
        degrees(limited_rad.y) / plane.pitchController.tau(),
        degrees(limited_rad.z) / plane.pitchController.tau()
    };

    for (uint8_t i=0; i<3; i++) {
        if (stick_active[i]) {
            rate_dps[i] = rate_dem_dps[i];
        }
    }

    return rate_dps;
}

#if HAL_LOGGING_ENABLED
/*
  log demanded and achieved rates and the air data the later control
  laws depend on
 */
void ModeFBWX::write_log(const Vector3f &rate_dem_dps)
{
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - last_log_ms < 40) {
        // 25Hz
        return;
    }
    last_log_ms = now_ms;

    const Vector3f &gyro = ahrs.get_gyro();

// @LoggerMessage: FBWX
// @Description: FBWX mode control law state
// @Field: TimeUS: Time since system startup
// @Field: RDes: demanded body roll rate
// @Field: R: achieved body roll rate
// @Field: PDes: demanded body pitch rate
// @Field: P: achieved body pitch rate
// @Field: YDes: demanded body yaw rate
// @Field: Y: achieved body yaw rate
// @Field: NzD: demanded normal load factor
// @Field: Nz: measured normal load factor, positive up
// @Field: AoA: angle of attack
// @Field: SSAD: demanded sideslip angle
// @Field: SSA: sideslip angle
// @Field: W: pitch stick blend, 0 for pitch rate demand and 1 for load factor demand
// @Field: Flg: control law state
// @FieldBitmaskEnum: Flg: ModeFBWX::Flag
    AP::logger().WriteStreaming("FBWX",
                                "TimeUS,RDes,R,PDes,P,YDes,Y,NzD,Nz,AoA,SSAD,SSA,W,Flg",
                                "skkkkkk--ddd--",
                                "F-------------",
                                "QffffffffffffH",
                                AP_HAL::micros64(),
                                rate_dem_dps.x,
                                degrees(gyro.x),
                                rate_dem_dps.y,
                                degrees(gyro.y),
                                rate_dem_dps.z,
                                degrees(gyro.z),
                                nz.demand,
                                nz.measured,
                                air_data.aoa.angle_deg,
                                ssa.demand,
                                air_data.ssa.angle_deg,
                                nz.blend,
                                flags);
}
#endif  // HAL_LOGGING_ENABLED

#endif  // MODE_FBWX_ENABLED
