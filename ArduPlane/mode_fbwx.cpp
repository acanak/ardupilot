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

    return true;
}

void ModeFBWX::update()
{
    // the attitude target is maintained in run(), fill in the roll
    // and pitch targets for the GCS and logs
    plane.nav_roll_cd = degrees(target_q.get_euler_roll()) * 100;
    plane.nav_pitch_cd = degrees(target_q.get_euler_pitch()) * 100;
}

/*
  true if rudder is under closed loop yaw rate control
 */
bool ModeFBWX::yaw_rate_control() const
{
    return surfaces.yaw && is_positive(yaw_rate_max.get()) && plane.yawController.rate_control_enabled();
}

void ModeFBWX::run()
{
    output_pilot_throttle();

    const bool use_yaw_rate = yaw_rate_control();

    // maximum rates for each body axis, deg/s
    const Vector3f rate_max_dps {
        MAX(roll_rate_max.get(), 0.0f),
        MAX(pitch_rate_max.get(), 0.0f),
        use_yaw_rate ? yaw_rate_max.get() : 0.0f
    };

    // pilot demanded body rates, deg/s
    const Vector3f pilot_rate_dps {
        float(plane.roll_in_expo(true) / SERVO_MAX) * rate_max_dps.x,
        float(plane.pitch_in_expo(true) / SERVO_MAX) * rate_max_dps.y,
        float(plane.rudder_in_expo(true) / SERVO_MAX) * rate_max_dps.z
    };

    const Vector3f rate_dem_dps = attitude_hold_rates(pilot_rate_dps, rate_max_dps);

    const float speed_scaler = plane.get_speed_scaler();

    SRV_Channels::set_output_scaled(SRV_Channel::k_aileron,
                                    plane.rollController.get_rate_out(rate_dem_dps.x, speed_scaler));
    SRV_Channels::set_output_scaled(SRV_Channel::k_elevator,
                                    plane.pitchController.get_rate_out(rate_dem_dps.y, speed_scaler));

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
    output_rudder_and_steering(rudder);

    flags = 0;
    if (use_yaw_rate) {
        flags |= uint16_t(Flag::YAW_RATE_CONTROL);
    }
    for (uint8_t i=0; i<3; i++) {
        if (!stick_active_last[i]) {
            flags |= uint16_t(Flag::HOLD_ROLL) << i;
        }
    }

#if HAL_LOGGING_ENABLED
    write_log(rate_dem_dps);
#endif
}

/*
  Maintain the attitude target and return the body rates needed to
  track it. An axis with stick input is given the pilot's rate
  directly and its attitude target follows the vehicle, an axis with
  no stick input holds the attitude it had when the stick was
  released. This is the same scheme as ACRO_LOCKING=2

  pilot_rate_dps is the pilot demanded body rate, rate_max_dps is the
  rate at full stick. An axis with a rate_max_dps of zero is not held.
 */
Vector3f ModeFBWX::attitude_hold_rates(const Vector3f &pilot_rate_dps, const Vector3f &rate_max_dps)
{
    const bool stick_active[3] {
        !is_zero(pilot_rate_dps.x),
        !is_zero(pilot_rate_dps.y),
        !is_zero(pilot_rate_dps.z)
    };

    // integrate the pilot's demand into the attitude target
    target_q.rotate_fast(pilot_rate_dps * (radians(1.0f) * plane.G_Dt));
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

    // attitude error as a rotation vector in body frame
    Vector3f error_rad;
    (ahrs_q.inverse() * target_q).to_axis_angle(error_rad);

    // limit the error on each axis. On the loop where a stick is
    // released the error is removed completely, so that the attitude
    // held is the one at the moment of release
    const float limit_s = constrain_float(hold_time_const.get(), 0.05f, 1.0f);
    Vector3f limited_rad;
    for (uint8_t i=0; i<3; i++) {
        float limit_rad = radians(rate_max_dps[i]) * limit_s;
        if (!stick_active[i] && stick_active_last[i]) {
            limit_rad = 0;
        }
        limited_rad[i] = constrain_float(error_rad[i], -limit_rad, limit_rad);
    }
    target_q.rotate_fast(limited_rad - error_rad);
    target_q.normalize();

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
            rate_dps[i] = pilot_rate_dps[i];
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
// @Field: Nz: measured normal load factor, positive up
// @Field: AoA: angle of attack
// @Field: SSA: sideslip angle
// @Field: Flg: control law state
// @FieldBitmaskEnum: Flg: ModeFBWX::Flag
    AP::logger().WriteStreaming("FBWX",
                                "TimeUS,RDes,R,PDes,P,YDes,Y,Nz,AoA,SSA,Flg",
                                "skkkkkk-dd-",
                                "F----------",
                                "QfffffffffH",
                                AP_HAL::micros64(),
                                rate_dem_dps.x,
                                degrees(gyro.x),
                                rate_dem_dps.y,
                                degrees(gyro.y),
                                rate_dem_dps.z,
                                degrees(gyro.z),
                                -AP::ins().get_accel().z / GRAVITY_MSS,
                                ahrs.getAOA(),
                                ahrs.getSSA(),
                                flags);
}
#endif  // HAL_LOGGING_ENABLED

#endif  // MODE_FBWX_ENABLED
