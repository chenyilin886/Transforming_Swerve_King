/**
 * @file RemoteControl.cpp
 * @brief Remote input to chassis velocity mapping.
 *
 * Data priority:
 * 1. Gimbal board data from CAN when the gimbal is online.
 * 2. Local DR16 data when the gimbal board is offline.
 */
#include "RemoteControl.hpp"
#include "../BSP/Remote/DR16.hpp"
#include "Variable.hpp"
#include "Communication/BoardComm.hpp"

// 全局遥控器速度映射实例
RemoteControl_t RemoteControl;

namespace
{

inline void RotateFieldCommandToChassis(float vx_raw, float vy_raw, float yaw_err, float &vx_out, float &vy_out)
{
    const float cos_yaw = cosf(yaw_err);
    const float sin_yaw = sinf(yaw_err);

    const float vx_rotated = vx_raw * cos_yaw + vy_raw * sin_yaw;
    const float vy_rotated = -vx_raw * sin_yaw + vy_raw * cos_yaw;

    vx_out = vx_rotated;
    vy_out = vy_rotated;
}

} // namespace

void RemoteControl_t::MapToChassis()
{
    const bool gimbal_online = BoardComm::gimbal_to_chassis.isConnectOnline();
    const bool follow_mode = gimbal_online && BoardComm::gimbal_to_chassis.getFollow();

    static bool last_follow_state = false;
    if (follow_mode != last_follow_state)
    {
        pid_chassis_follow.clearPID();
    }
    last_follow_state = follow_mode;

    if (gimbal_online)
    {
        float lx = BoardComm::gimbal_to_chassis.getLX();
        float ly = BoardComm::gimbal_to_chassis.getLY();
        float rotating_vel = BoardComm::gimbal_to_chassis.getRotatingVel();

        lx = ApplyDeadZone(lx, Remote_Params.dead_zone);
        ly = ApplyDeadZone(ly, Remote_Params.dead_zone);
        rotating_vel = ApplyDeadZone(rotating_vel, Remote_Params.dead_zone);

        float vx_raw = ly * Remote_Params.max_vx;
        float vy_raw = lx * Remote_Params.max_vy;

        if (follow_mode)
        {
            float yaw_err = BoardComm::gimbal_to_chassis.getEncoderAngleErr();
            while (yaw_err > 3.141592653589793f)
                yaw_err -= 6.283185307179586f;
            while (yaw_err < -3.141592653589793f)
                yaw_err += 6.283185307179586f;

            if (fabs(yaw_err) < ChassisFollow_Params.dead_zone)
            {
                yaw_err = 0.0f;
            }

            Kpid_t kpid_follow(ChassisFollow_Params.kp,
                               ChassisFollow_Params.ki,
                               ChassisFollow_Params.kd);

            pid_chassis_follow.GetPidPos(
                kpid_follow,
                0.0f,
                yaw_err,
                ChassisFollow_Params.max_vw);
            float vw_follow = pid_chassis_follow.GetCout();

            float vx_rotated = 0.0f;
            float vy_rotated = 0.0f;
            RotateFieldCommandToChassis(vy_raw, vx_raw, yaw_err, vx_rotated, vy_rotated);

            Wheel_Data.vx = vx_rotated;
            Wheel_Data.vy = vy_rotated;
            Wheel_Data.vw = vw_follow;
            return;
        }

        const bool rotating_mode = BoardComm::gimbal_to_chassis.getRotating();
        float yaw_err = BoardComm::gimbal_to_chassis.getEncoderAngleErr();
        while (yaw_err > 3.141592653589793f)
            yaw_err -= 6.283185307179586f;
        while (yaw_err < -3.141592653589793f)
            yaw_err += 6.283185307179586f;

        float vx_rotated = 0.0f;
        float vy_rotated = 0.0f;
        RotateFieldCommandToChassis(vy_raw, vx_raw, yaw_err, vx_rotated, vy_rotated);

        Wheel_Data.vx = vx_rotated;
        Wheel_Data.vy = vy_rotated;
        Wheel_Data.vw = rotating_mode ? rotating_vel * Remote_Params.max_vw : 0.0f;
        return;
    }

    if (!DR16.IsOnline())
    {
        Wheel_Data.vx = 0.0f;
        Wheel_Data.vy = 0.0f;
        Wheel_Data.vw = 0.0f;
        return;
    }

    float ch0 = Remote_Data.channel[0];
    float ch1 = Remote_Data.channel[1];

    ch0 = ApplyDeadZone(ch0, Remote_Params.dead_zone);
    ch1 = ApplyDeadZone(ch1, Remote_Params.dead_zone);

    float vx_raw = ch1 * Remote_Params.max_vx;
    float vy_raw = ch0 * Remote_Params.max_vy;

    const bool local_variable_gyro =
        (Remote_Data.switch_left == 3 && Remote_Data.switch_right == 1);
    const bool local_fixed_gyro =
        (Remote_Data.switch_left == 1 && Remote_Data.switch_right == 3);
    const bool local_translation_enabled = !local_variable_gyro;

    Wheel_Data.vx = local_translation_enabled ? vy_raw : 0.0f;
    Wheel_Data.vy = local_translation_enabled ? vx_raw : 0.0f;

    if (local_variable_gyro)
    {
        Wheel_Data.vw = ch0 * Remote_Params.max_vw;
    }
    else if (local_fixed_gyro)
    {
        Wheel_Data.vw = 0.5f * Remote_Params.max_vw;
    }
    else
    {
        Wheel_Data.vw = 0.0f;
    }
}

float RemoteControl_t::ApplyDeadZone(float value, float dead_zone)
{
    // Return zero when the input is inside the dead zone.
    if (value > -dead_zone && value < dead_zone)
    {
        return 0.0f;
    }
    return value;
}
