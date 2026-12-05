#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 2027 新龟哨下板一体化控制模块：大 Yaw DM4310 随动/直控 + M2006 拨弹四重安全门控与虚拟热量 + 跨板状态同步 / Lower sentry base controller
depends:
- QDU-Robomaster/Motor@same-or-dev
- QDU-Robomaster/Chassis@same-or-dev
- QDU-Robomaster/Referee@same-or-dev
- SCNU-Vanguard/TurtleHead@same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "Chassis.hpp"
#include "Motor.hpp"
#include "Omni.hpp"
#include "Referee.hpp"
#include "TurtleProtocol.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "message.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

/**
 * @brief 2027 新龟哨下板控制模块（1 kHz 主环 + 5 拍拨弹慢环）。
 *        Lower-board big yaw controller, gated M2006 feeder with virtual heat
 *        budget, and ChassisMode relay to Chassis<Omni>.
 */
class TurtleBase
{
 public:
  enum class JamState : uint8_t
  {
    NORMAL = 0U,
    SUSPECT = 1U,
    CONFIRM = 2U,
    PROCESS = 3U,
  };

  struct Param
  {
    // 大 Yaw DM4310（4:1 减速比）参数
    LibXR::PID<float>::Param pid_big_follow = {1.0f, 3.0f, 0.0f, 0.0f, 0.0f, 3.0f, false};
    LibXR::PID<float>::Param pid_big_angle = {1.0f, 8.0f, 0.0f, 0.002f, 0.0f, 6.0f, true};
    LibXR::PID<float>::Param pid_big_omega = {1.0f, 0.8f, 1.0f, 0.0f, 0.5f, 4.0f, false};
    float big_yaw_zero = -1.557231f;
    float big_yaw_ratio = 4.0f;
    float big_yaw_follow_sign = 1.0f;
    float small_yaw_deadband = 0.03f;
    float big_yaw_follow_slew = 4.0f;  ///< FOLLOW 模式下大 Yaw 目标角速率上限 (rad/s)
    bool big_yaw_imu_reverse = false;
    float hold_vel_tol = 0.12f;
    uint32_t hold_settle_ms = 40U;

    // 拨弹盘 M2006 参数
    LibXR::PID<float>::Param pid_trig_speed = {1.0f, 0.008f, 0.0128f, 0.0f, 4.6875f, 0.9f, false};
    LibXR::PID<float>::Param pid_trig_angle = {1.0f, 10.0f, 0.0f, 0.0f, 0.0f, 12.0f, false};
    float trig_reduction_ratio = 36.0f;
    uint8_t bullets_per_rev = 8U;
    float manual_shots_per_sec = 8.0f;
    float fire_rate_ramp = 10.0f;
    float stop_brake_curr_norm = 0.3f;
    float stop_release_rotor_rpm = 36.0f;
    float jam_curr_norm_threshold = 0.88f;
    float jam_torque_threshold = 0.027f;
    uint32_t jam_confirm_ms = 300U;
    uint32_t jam_process_ms = 1000U;
    float jam_motion_reset_rad = 0.314159f;
    float jam_back_angle_rad = 0.261799f;
    float jam_arrive_rad = 0.5f;
    float heat_per_shot = 10.0f;
    float heat_margin = 10.0f;

    // 保鲜超时参数
    uint32_t ctrl_sync_timeout_ms = 100U;
    uint32_t imu_timeout_ms = 50U;
    uint32_t small_yaw_timeout_ms = 100U;
    uint32_t ref_timeout_ms = 500U;

    // Topic 名
    const char* ctrl_sync_topic = "sentry_ctrl_sync";
    const char* small_yaw_topic = "small_yaw_angle";
    const char* big_yaw_euler_topic = "big_yaw_euler";
    const char* big_yaw_gyro_topic = "big_yaw_gyro";
    const char* yaw_angle_topic = "yawmotor_angle";
    const char* pit_angle_topic = "pitchmotor_angle";
    const char* base_status_topic = "turtle_base_status";
    const char* bullet_count_topic = "launcher_bullet_count";
    const char* launcher_ref_topic = "launcher_ref";

    uint32_t task_stack_depth = 2048U;
    LibXR::Thread::Priority thread_priority = LibXR::Thread::Priority::HIGH;
  };

  TurtleBase(Motor& motor_big_yaw, Motor& motor_feeder, Chassis<Omni>& chassis,
             const Param& param = {})
      : motor_big_yaw_(motor_big_yaw),
        motor_feeder_(motor_feeder),
        chassis_(chassis),
        param_(param),
        pid_big_follow_(param.pid_big_follow),
        pid_big_angle_(param.pid_big_angle),
        pid_big_omega_(param.pid_big_omega),
        pid_trig_speed_(param.pid_trig_speed),
        pid_trig_angle_(param.pid_trig_angle),
        topic_ctrl_sync_(
            LibXR::Topic::CreateTopic<TurtleSentry::SentryCtrlSync>(param.ctrl_sync_topic)),
        topic_small_yaw_(LibXR::Topic::CreateTopic<float>(param.small_yaw_topic)),
        topic_big_euler_(
            LibXR::Topic::CreateTopic<LibXR::EulerAngle<float>>(param.big_yaw_euler_topic)),
        topic_big_gyro_(LibXR::Topic::CreateTopic<Eigen::Matrix<float, 3, 1>>(
            param.big_yaw_gyro_topic)),
        topic_yaw_angle_(LibXR::Topic::CreateTopic<float>(param.yaw_angle_topic)),
        topic_pit_angle_(LibXR::Topic::CreateTopic<float>(param.pit_angle_topic)),
        topic_base_status_(LibXR::Topic::CreateTopic<TurtleSentry::TurtleBaseStatus>(
            param.base_status_topic)),
        topic_bullet_count_(LibXR::Topic::CreateTopic<uint16_t>(param.bullet_count_topic))
  {
    thread_.Create(this, ThreadFunc, "turtle_base", param_.task_stack_depth,
                   param_.thread_priority);
  }

  void OnMonitor() {}

 private:
  static float WrapPi(float angle)
  {
    return std::remainderf(angle, static_cast<float>(LibXR::TWO_PI));
  }

  static void ThreadFunc(TurtleBase* self) { self->RunLoop(); }

  static uint16_t NextEpoch(uint16_t cur)
  {
    return static_cast<uint16_t>((cur == 65535U) ? 1U : (cur + 1U));
  }

  static void DriveDMMotor(Motor& motor, const Motor::Feedback& fb, float torque_cmd,
                           LibXR::PID<float>& pid_ang, LibXR::PID<float>& pid_vel)
  {
    if (fb.temp > 90.0f)
    {
      pid_ang.Reset();
      pid_vel.Reset();
      motor.Disable();
      return;
    }
    if (fb.state == 0U)
    {
      pid_ang.Reset();
      pid_vel.Reset();
      motor.Enable();
    }
    else if (fb.state != 1U)
    {
      pid_ang.Reset();
      pid_vel.Reset();
      motor.ClearError();
    }
    else
    {
      Motor::MotorCmd cmd{};
      cmd.mode = Motor::ControlMode::MODE_TORQUE;
      cmd.torque = torque_cmd;
      motor.Control(cmd);
    }
  }

  void RunFeederSlowStep(float dt, bool gates_ok, bool trig_ok,
                         const Motor::Feedback& fb_trig,
                         const TurtleSentry::SentryCtrlSync& sync,
                         bool ref_fresh, const Referee::LauncherPack& ref_data)
  {
    if (trig_ok)
    {
      const float cur_wrap = fb_trig.abs_angle;
      if (!has_trig_unwrap_)
      {
        last_trig_wrap_ = cur_wrap;
        trig_total_rad_ = cur_wrap;
        has_trig_unwrap_ = true;
      }
      else
      {
        trig_total_rad_ +=
            std::remainderf(cur_wrap - last_trig_wrap_, static_cast<float>(LibXR::TWO_PI));
        last_trig_wrap_ = cur_wrap;
      }
    }
    else
    {
      has_trig_unwrap_ = false;
      has_bullet_baseline_ = false;
      partial_bullet_rad_ = 0.0f;
    }

    // 虚拟热量冷却与裁判热量对账（断链不重置虚拟热量，防止刷新出额外预算）
    const float cool_rate =
        ref_fresh
            ? static_cast<float>(ref_data.rs.shooter_cooling_value + ref_data.rb.cooling_acc)
            : 0.0f;
    virtual_heat_ = std::max(0.0f, virtual_heat_ - cool_rate * dt);
    if (ref_fresh)
    {
      const float ref_heat = static_cast<float>(ref_data.ph.launcher_id1_17_heat);
      if (ref_heat > virtual_heat_)
      {
        virtual_heat_ = ref_heat;
      }
    }

    const float heat_limit =
        ref_fresh ? static_cast<float>(ref_data.rs.shooter_heat_limit) : 0.0f;
    const bool heat_ok =
        ref_fresh && (ref_data.rs.power_launcher_output != 0U) &&
        ((heat_limit <= 0.0f) || ((virtual_heat_ + param_.heat_margin) <= heat_limit));

    const bool full_gates_ok = gates_ok && trig_ok && heat_ok && !fault_latch_;

    if (!full_gates_ok)
    {
      waiting_release_ = true;
      jam_state_ = JamState::NORMAL;
      jam_timer_ms_ = 0U;
      fire_rate_ramp_ = 0.0f;
      pid_trig_angle_.Reset();
      pid_trig_speed_.Reset();

      if (trig_ok)
      {
        const float rotor_rpm = std::fabs(fb_trig.omega) * 60.0f /
                                static_cast<float>(LibXR::TWO_PI);
        if (rotor_rpm > param_.stop_release_rotor_rpm)
        {
          const float brake_curr =
              std::clamp(pid_trig_speed_.Calculate(0.0f, fb_trig.omega, dt),
                         -param_.stop_brake_curr_norm, param_.stop_brake_curr_norm);
          Motor::MotorCmd cmd{};
          cmd.mode = Motor::ControlMode::MODE_CURRENT;
          cmd.velocity = brake_curr;
          motor_feeder_.Control(cmd);
        }
        else
        {
          motor_feeder_.Relax();
        }
      }
      else
      {
        motor_feeder_.Relax();
      }
      return;
    }

    const bool is_fire =
        ((sync.flags & TurtleSentry::SentryCtrlSync::FLAG_IS_FIRE) != 0U);
    if (waiting_release_)
    {
      if (!is_fire)
      {
        waiting_release_ = false;
      }
      else
      {
        fire_rate_ramp_ = 0.0f;
        pid_trig_speed_.Reset();
        motor_feeder_.Relax();
        return;
      }
    }

    if (!is_fire)
    {
      jam_state_ = JamState::NORMAL;
      jam_timer_ms_ = 0U;
      fire_rate_ramp_ = 0.0f;
      const float rotor_rpm =
          std::fabs(fb_trig.omega) * 60.0f / static_cast<float>(LibXR::TWO_PI);
      if (rotor_rpm > param_.stop_release_rotor_rpm)
      {
        const float brake_curr =
            std::clamp(pid_trig_speed_.Calculate(0.0f, fb_trig.omega, dt),
                       -param_.stop_brake_curr_norm, param_.stop_brake_curr_norm);
        Motor::MotorCmd cmd{};
        cmd.mode = Motor::ControlMode::MODE_CURRENT;
        cmd.velocity = brake_curr;
        motor_feeder_.Control(cmd);
      }
      else
      {
        pid_trig_speed_.Reset();
        motor_feeder_.Relax();
      }
      return;
    }

    // 发弹计数与虚拟热量递增
    const float step_rad =
        (static_cast<float>(LibXR::TWO_PI) / static_cast<float>(param_.bullets_per_rev)) *
        param_.trig_reduction_ratio;
    if (!has_bullet_baseline_)
    {
      furthest_rad_ = trig_total_rad_;
      has_bullet_baseline_ = true;
    }
    else if (trig_total_rad_ > furthest_rad_)
    {
      if ((jam_state_ != JamState::CONFIRM) && (jam_state_ != JamState::PROCESS))
      {
        partial_bullet_rad_ += (trig_total_rad_ - furthest_rad_);
        if (step_rad > 0.0f)
        {
          const uint32_t done = static_cast<uint32_t>(partial_bullet_rad_ / step_rad);
          if (done > 0U)
          {
            partial_bullet_rad_ -= static_cast<float>(done) * step_rad;
            bullet_count_ = static_cast<uint16_t>(bullet_count_ + done);
            virtual_heat_ += static_cast<float>(done) * param_.heat_per_shot;
          }
        }
      }
      furthest_rad_ = trig_total_rad_;
    }

    // 卡弹判定与回拨
    const bool high_load =
        (std::fabs(fb_trig.torque) >= param_.jam_torque_threshold) ||
        (std::fabs(last_trig_curr_norm_) >= param_.jam_curr_norm_threshold);
    switch (jam_state_)
    {
      case JamState::NORMAL:
        if (high_load)
        {
          jam_timer_ms_ = 0U;
          jam_motion_ref_rad_ = trig_total_rad_;
          jam_state_ = JamState::SUSPECT;
        }
        break;
      case JamState::SUSPECT:
        if (!high_load)
        {
          jam_state_ = JamState::NORMAL;
          jam_timer_ms_ = 0U;
        }
        else if (std::fabs(trig_total_rad_ - jam_motion_ref_rad_) >=
                 param_.jam_motion_reset_rad)
        {
          jam_motion_ref_rad_ = trig_total_rad_;
          jam_timer_ms_ = 0U;
        }
        else
        {
          jam_timer_ms_ += 5U;
          if (jam_timer_ms_ >= param_.jam_confirm_ms)
          {
            jam_backoff_target_rad_ =
                trig_total_rad_ -
                param_.jam_back_angle_rad * param_.trig_reduction_ratio;
            jam_state_ = JamState::CONFIRM;
          }
        }
        break;
      case JamState::CONFIRM:
        jam_timer_ms_ = 0U;
        pid_trig_angle_.Reset();
        pid_trig_speed_.Reset();
        jam_state_ = JamState::PROCESS;
        break;
      case JamState::PROCESS:
        jam_timer_ms_ += 5U;
        if ((std::fabs(jam_backoff_target_rad_ - trig_total_rad_) < param_.jam_arrive_rad) ||
            (jam_timer_ms_ >= param_.jam_process_ms))
        {
          jam_state_ = JamState::NORMAL;
          pid_trig_speed_.Reset();
        }
        break;
    }

    float out_curr_norm = 0.0f;
    if ((jam_state_ == JamState::CONFIRM) || (jam_state_ == JamState::PROCESS))
    {
      const float omega_sp =
          pid_trig_angle_.Calculate(jam_backoff_target_rad_, trig_total_rad_, dt);
      out_curr_norm = pid_trig_speed_.Calculate(omega_sp, fb_trig.omega, dt);
      fire_rate_ramp_ = 0.0f;
    }
    else
    {
      const float max_delta = param_.fire_rate_ramp * dt;
      fire_rate_ramp_ +=
          std::clamp(param_.manual_shots_per_sec - fire_rate_ramp_, -max_delta, max_delta);
      const float target_rotor_omega =
          (fire_rate_ramp_ / static_cast<float>(param_.bullets_per_rev)) *
          param_.trig_reduction_ratio * static_cast<float>(LibXR::TWO_PI);
      out_curr_norm = pid_trig_speed_.Calculate(target_rotor_omega, fb_trig.omega, dt);
    }

    last_trig_curr_norm_ = out_curr_norm;
    Motor::MotorCmd cmd{};
    cmd.mode = Motor::ControlMode::MODE_CURRENT;
    cmd.velocity = out_curr_norm;
    motor_feeder_.Control(cmd);
  }

  void RunLoop()
  {
    LibXR::Topic::ASyncSubscriber<TurtleSentry::SentryCtrlSync> sync_sub(
        param_.ctrl_sync_topic);
    LibXR::Topic::ASyncSubscriber<float> small_yaw_sub(param_.small_yaw_topic);
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> big_euler_sub(
        param_.big_yaw_euler_topic);
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> big_gyro_sub(
        param_.big_yaw_gyro_topic);
    LibXR::Topic::ASyncSubscriber<Referee::LauncherPack> ref_sub(param_.launcher_ref_topic);

    sync_sub.StartWaiting();
    small_yaw_sub.StartWaiting();
    big_euler_sub.StartWaiting();
    big_gyro_sub.StartWaiting();
    ref_sub.StartWaiting();

    auto last_wake = LibXR::Timebase::GetMilliseconds();
    auto last_step_us = LibXR::Timebase::GetMicroseconds();
    LibXR::MicrosecondTimestamp last_sync_us = 0U;
    LibXR::MicrosecondTimestamp last_small_yaw_us = 0U;
    LibXR::MicrosecondTimestamp last_big_euler_us = 0U;
    LibXR::MicrosecondTimestamp last_big_gyro_us = 0U;
    LibXR::MicrosecondTimestamp last_ref_us = 0U;
    LibXR::MicrosecondTimestamp last_status_pub_us = 0U;

    bool has_sync = false;
    bool has_small_yaw = false;
    bool has_big_euler = false;
    bool has_big_gyro = false;
    bool has_ref = false;

    bool link_was_fresh = false;
    uint8_t last_chassis_mode = 0xFFU;
    auto prev_big_mode = TurtleSentry::BigYawMode::RELAX;
    float big_target_yaw = 0.0f;
    uint32_t hold_settle_acc_ms = 0U;
    uint8_t hold_ack_seq = 0U;
    uint32_t slow_div = 0U;

    TurtleSentry::SentryCtrlSync sync_data{};
    float small_yaw_angle = 0.0f;
    LibXR::EulerAngle<float> big_euler{};
    Eigen::Matrix<float, 3, 1> big_gyro{0.0f, 0.0f, 0.0f};
    Referee::LauncherPack ref_data{};
    TurtleSentry::TurtleBaseStatus last_pub_status{};

    topic_pit_angle_.Publish(0.0f);

    while (true)
    {
      const auto now_us = LibXR::Timebase::GetMicroseconds();

      if (sync_sub.Available())
      {
        sync_data = sync_sub.GetData();
        has_sync = (sync_data.state_seq != 0U);
        if (has_sync)
        {
          last_sync_us = now_us;
        }
        sync_sub.StartWaiting();
      }
      if (small_yaw_sub.Available())
      {
        small_yaw_angle = small_yaw_sub.GetData();
        if (std::isfinite(small_yaw_angle))
        {
          has_small_yaw = true;
          last_small_yaw_us = now_us;
        }
        small_yaw_sub.StartWaiting();
      }
      if (big_euler_sub.Available())
      {
        big_euler = big_euler_sub.GetData();
        if (std::isfinite(big_euler.Yaw()) && std::isfinite(big_euler.Pitch()) &&
            std::isfinite(big_euler.Roll()))
        {
          has_big_euler = true;
          last_big_euler_us = now_us;
        }
        big_euler_sub.StartWaiting();
      }
      if (big_gyro_sub.Available())
      {
        big_gyro = big_gyro_sub.GetData();
        if (std::isfinite(big_gyro.x()) && std::isfinite(big_gyro.y()) &&
            std::isfinite(big_gyro.z()))
        {
          has_big_gyro = true;
          last_big_gyro_us = now_us;
        }
        big_gyro_sub.StartWaiting();
      }
      if (ref_sub.Available())
      {
        ref_data = ref_sub.GetData();
        has_ref = true;
        last_ref_us = now_us;
        ref_sub.StartWaiting();
      }

      float dt = (now_us - last_step_us).ToSecondf();
      last_step_us = now_us;
      if (!std::isfinite(dt) || (dt <= 0.0f) || (dt > 0.05f))
      {
        dt = 0.001f;
      }

      const bool sync_fresh =
          has_sync && ((now_us - last_sync_us).ToMillisecond() <= param_.ctrl_sync_timeout_ms);
      const bool big_imu_fresh =
          has_big_euler && has_big_gyro &&
          ((now_us - last_big_euler_us).ToMillisecond() <= param_.imu_timeout_ms) &&
          ((now_us - last_big_gyro_us).ToMillisecond() <= param_.imu_timeout_ms);
      const bool small_yaw_fresh =
          has_small_yaw &&
          ((now_us - last_small_yaw_us).ToMillisecond() <= param_.small_yaw_timeout_ms);
      const bool ref_fresh =
          has_ref && ((now_us - last_ref_us).ToMillisecond() <= param_.ref_timeout_ms);

      // 失联判定与会话重授权挑战更新
      if (!sync_fresh)
      {
        if (link_was_fresh)
        {
          auth_epoch_ = NextEpoch(auth_epoch_);
          link_was_fresh = false;
        }
        waiting_release_ = true;
      }
      else
      {
        link_was_fresh = true;
      }

      // 分发底盘模式给未改动的 Chassis<Omni>
      const uint8_t target_chassis_mode = sync_fresh ? sync_data.chassis_mode : 0U;
      if (target_chassis_mode != last_chassis_mode)
      {
        chassis_.EventHandler(target_chassis_mode);
        last_chassis_mode = target_chassis_mode;
      }

      // 大 Yaw 控制环（1 kHz）
      const bool big_ok = (motor_big_yaw_.Update() == LibXR::ErrorCode::OK);
      const auto& fb_big = motor_big_yaw_.GetFeedback();
      const float big_yaw_rel =
          WrapPi((fb_big.position - param_.big_yaw_zero) / param_.big_yaw_ratio);
      if (big_ok && std::isfinite(big_yaw_rel))
      {
        topic_yaw_angle_.Publish(big_yaw_rel, now_us);
      }

      const float big_ins_yaw =
          param_.big_yaw_imu_reverse ? -big_euler.Yaw() : big_euler.Yaw();
      const float big_ins_gyro_z =
          param_.big_yaw_imu_reverse ? -big_gyro.z() : big_gyro.z();

      auto big_mode = sync_fresh
                          ? static_cast<TurtleSentry::BigYawMode>(sync_data.big_yaw_mode)
                          : TurtleSentry::BigYawMode::RELAX;
      if (!big_ok || !big_imu_fresh)
      {
        big_mode = TurtleSentry::BigYawMode::RELAX;
      }

      if (big_mode == TurtleSentry::BigYawMode::RELAX)
      {
        motor_big_yaw_.Relax();
        pid_big_follow_.Reset();
        pid_big_angle_.Reset();
        pid_big_omega_.Reset();
        hold_settle_acc_ms = 0U;
        hold_ack_seq = 0U;
        prev_big_mode = TurtleSentry::BigYawMode::RELAX;
      }
      else
      {
        if (big_mode != prev_big_mode)
        {
          pid_big_follow_.Reset();
          pid_big_angle_.Reset();
          pid_big_omega_.Reset();
          big_target_yaw = big_ins_yaw;
          hold_settle_acc_ms = 0U;
          if (big_mode != TurtleSentry::BigYawMode::HOLD)
          {
            hold_ack_seq = 0U;
          }
          prev_big_mode = big_mode;
        }

        if (big_mode == TurtleSentry::BigYawMode::HOLD)
        {
          if (std::fabs(big_ins_gyro_z) <= param_.hold_vel_tol)
          {
            if (hold_settle_acc_ms < param_.hold_settle_ms)
            {
              hold_settle_acc_ms += 1U;
            }
            if ((hold_settle_acc_ms >= param_.hold_settle_ms) && (sync_data.hold_seq != 0U))
            {
              hold_ack_seq = sync_data.hold_seq;
            }
          }
          else
          {
            hold_settle_acc_ms = 0U;
          }
          const float omega_sp =
              pid_big_angle_.Calculate(big_target_yaw, big_ins_yaw, dt);
          const float torque_cmd =
              pid_big_omega_.Calculate(omega_sp, big_ins_gyro_z, dt);
          DriveDMMotor(motor_big_yaw_, fb_big, torque_cmd, pid_big_angle_, pid_big_omega_);
        }
        else if (big_mode == TurtleSentry::BigYawMode::DIRECT)
        {
          hold_ack_seq = 0U;
          const float target =
              std::isfinite(sync_data.big_yaw_target) ? sync_data.big_yaw_target : big_ins_yaw;
          const float omega_sp = pid_big_angle_.Calculate(target, big_ins_yaw, dt);
          const float torque_cmd =
              pid_big_omega_.Calculate(omega_sp, big_ins_gyro_z, dt);
          DriveDMMotor(motor_big_yaw_, fb_big, torque_cmd, pid_big_angle_, pid_big_omega_);
        }
        else  // BigYawMode::FOLLOW
        {
          hold_ack_seq = 0U;
          float omega_sp = 0.0f;
          if (small_yaw_fresh && (std::fabs(small_yaw_angle) > param_.small_yaw_deadband))
          {
            omega_sp = std::clamp(
                pid_big_follow_.Calculate(0.0f, -param_.big_yaw_follow_sign * small_yaw_angle,
                                          dt),
                -param_.big_yaw_follow_slew, param_.big_yaw_follow_slew);
          }
          const float torque_cmd =
              pid_big_omega_.Calculate(omega_sp, big_ins_gyro_z, dt);
          DriveDMMotor(motor_big_yaw_, fb_big, torque_cmd, pid_big_follow_, pid_big_omega_);
        }
      }

      // 每 5 拍（5 ms）执行拨弹门控与虚拟热量控制
      bool trig_ok_snapshot = false;
      if ((slow_div % 5U) == 0U)
      {
        trig_ok_snapshot = (motor_feeder_.Update() == LibXR::ErrorCode::OK);
        const auto& fb_trig = motor_feeder_.GetFeedback();
        const bool feeder_mode_ok =
            (sync_data.feeder_mode ==
             static_cast<uint8_t>(TurtleSentry::FeederMode::CONTINUOUS));
        const bool head_ready =
            ((sync_data.flags & TurtleSentry::SentryCtrlSync::FLAG_NECK_EXTENDED) != 0U) &&
            ((sync_data.flags & TurtleSentry::SentryCtrlSync::FLAG_FRIC_READY) != 0U);
        const bool gates_ok = sync_fresh && (sync_data.auth_ack == auth_epoch_) &&
                              feeder_mode_ok && head_ready;

        RunFeederSlowStep(0.005f, gates_ok, trig_ok_snapshot, fb_trig, sync_data,
                          ref_fresh, ref_data);
        last_trig_ok_ = trig_ok_snapshot;
      }
      ++slow_div;

      // 发布下板状态快照（边沿立即发，稳态每 10 ms / 100 Hz 心跳发）
      TurtleSentry::TurtleBaseStatus status_now{};
      status_now.auth_epoch = auth_epoch_;
      status_now.bullet_count = bullet_count_;
      status_now.hold_ack_seq = hold_ack_seq;
      status_now.flags =
          (((jam_state_ == JamState::CONFIRM) || (jam_state_ == JamState::PROCESS))
               ? TurtleSentry::TurtleBaseStatus::FLAG_JAM_ACTIVE
               : 0U) |
          (fault_latch_ ? TurtleSentry::TurtleBaseStatus::FLAG_FAULT_LATCH : 0U) |
          (waiting_release_ ? TurtleSentry::TurtleBaseStatus::FLAG_WAITING_RELEASE : 0U) |
          (big_ok ? TurtleSentry::TurtleBaseStatus::FLAG_BIG_YAW_ONLINE : 0U) |
          (last_trig_ok_ ? TurtleSentry::TurtleBaseStatus::FLAG_FEEDER_ONLINE : 0U);

      const bool status_edge =
          (status_now.auth_epoch != last_pub_status.auth_epoch) ||
          (status_now.bullet_count != last_pub_status.bullet_count) ||
          (status_now.hold_ack_seq != last_pub_status.hold_ack_seq) ||
          (status_now.flags != last_pub_status.flags);
      const bool status_periodic =
          ((now_us - last_status_pub_us).ToMillisecond() >= 10U);
      if (status_edge || status_periodic)
      {
        topic_base_status_.Publish(status_now, now_us);
        topic_bullet_count_.Publish(status_now.bullet_count, now_us);
        last_pub_status = status_now;
        last_status_pub_us = now_us;
      }

      LibXR::Thread::SleepUntil(last_wake, 1);
    }
  }

  Motor& motor_big_yaw_;
  Motor& motor_feeder_;
  Chassis<Omni>& chassis_;
  Param param_;

  LibXR::PID<float> pid_big_follow_;
  LibXR::PID<float> pid_big_angle_;
  LibXR::PID<float> pid_big_omega_;
  LibXR::PID<float> pid_trig_speed_;
  LibXR::PID<float> pid_trig_angle_;

  LibXR::Topic topic_ctrl_sync_;
  LibXR::Topic topic_small_yaw_;
  LibXR::Topic topic_big_euler_;
  LibXR::Topic topic_big_gyro_;
  LibXR::Topic topic_yaw_angle_;
  LibXR::Topic topic_pit_angle_;
  LibXR::Topic topic_base_status_;
  LibXR::Topic topic_bullet_count_;

  uint16_t auth_epoch_ = 1U;
  uint16_t bullet_count_ = 0U;
  bool waiting_release_ = true;
  bool fault_latch_ = false;
  bool last_trig_ok_ = false;

  bool has_trig_unwrap_ = false;
  float last_trig_wrap_ = 0.0f;
  float trig_total_rad_ = 0.0f;
  bool has_bullet_baseline_ = false;
  float furthest_rad_ = 0.0f;
  float partial_bullet_rad_ = 0.0f;
  float virtual_heat_ = 0.0f;
  float fire_rate_ramp_ = 0.0f;
  float last_trig_curr_norm_ = 0.0f;
  JamState jam_state_ = JamState::NORMAL;
  uint32_t jam_timer_ms_ = 0U;
  float jam_motion_ref_rad_ = 0.0f;
  float jam_backoff_target_rad_ = 0.0f;

  LibXR::Thread thread_;
};
