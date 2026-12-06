#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 2027 新龟哨下板一体化控制模块：大 Yaw DM4310 随动/直控与 Chassis<Omni> 模式转发 / Lower sentry base controller
depends:
- QDU-Robomaster/Motor@same-or-dev
- QDU-Robomaster/Chassis@same-or-dev
- SCNU-Vanguard/TurtleHead@same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdint>

// clang-format off
#include "transform.hpp"
// clang-format on

#include "Chassis.hpp"
#include "Motor.hpp"
#include "Omni.hpp"
#include "TurtleProtocol.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "message.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"

/**
 * @brief 2027 哨兵下板大 Yaw 与底盘中继配置参数。
 *        Configuration parameters for the 2027 lower sentry big-yaw controller and
 * chassis relay.
 */
struct TurtleBaseParam
{
  // 大 Yaw DM4310（4:1 减速比）参数 / Big-yaw DM4310 (4:1 reduction) parameters
  LibXR::PID<float>::Param pid_big_follow = {
      1.0f, 3.0f, 0.0f, 0.0f,
      0.0f, 3.0f, false};  ///< FOLLOW 随动外环 PID / FOLLOW outer PID
  LibXR::PID<float>::Param pid_big_angle = {
      1.0f, 8.0f, 0.0f, 0.002f,
      0.0f, 6.0f, true};  ///< HOLD/DIRECT 角度环 PID / HOLD/DIRECT angle PID
  LibXR::PID<float>::Param pid_big_omega = {
      1.0f, 0.8f, 1.0f, 0.0f,
      0.5f, 4.0f, false};  ///< 大 Yaw 角速度内环 PID / Big-yaw rate PID
  float big_yaw_zero =
      -1.557231f;  ///< 大 Yaw 相对底盘零点编码器偏置 (rad) / Encoder zero offset
  float big_yaw_ratio = 4.0f;        ///< 大 Yaw 减速比 / Big-yaw gear ratio
  float big_yaw_follow_sign = 1.0f;  ///< FOLLOW 随动极性符号 / FOLLOW sign
  float small_yaw_deadband = 0.03f;  ///< FOLLOW 小 Yaw 死区 (rad) / Small-yaw deadband
  float big_yaw_follow_slew =
      4.0f;  ///< FOLLOW 模式下大 Yaw 目标角速率上限 (rad/s) / Max follow slew
  bool big_yaw_imu_reverse =
      false;  ///< 大 Yaw IMU 极性取反 / Reverse big-yaw IMU polarity
  float hold_vel_tol =
      0.12f;  ///< HOLD/LOCK_ZERO 静止判定速度容差 (rad/s) / Settle velocity tol
  uint32_t hold_settle_ms =
      40U;  ///< HOLD/LOCK_ZERO 静止判定保持时间 (ms) / Settle duration (ms)
  float shrink_chassis_omega_max =
      4.0f;  ///< LOCK_ZERO 下底盘最大角速度 (rad/s) / Max shrink spin rate
  float shrink_chassis_alpha_max =
      10.0f;  ///< LOCK_ZERO 下底盘最大角加速度 (rad/s^2) / Max shrink accel
  float chassis_max_omega =
      10.4f;  ///< 底盘归一化 wz=1 对应角速度 (rad/s) / Chassis full-scale omega
  float shrink_alpha_ff =
      0.12f;  ///< 底盘角加速度对大 Yaw 前馈系数 (N·m/(rad/s^2)) / Accel FF gain
  float shrink_ff_limit = 1.5f;  ///< 缩头角加速度前馈力矩限幅 (N·m) / Accel FF clamp
  float lock_hold_tol_angle =
      1.2f;  ///< 锁定保持阶段角度容差 (rad) / Lock hold angle tolerance
  float lock_hold_tol_vel =
      4.0f;  ///< 锁定保持阶段速度容差 (rad/s) / Lock hold speed tolerance
  bool chassis_cmd_flip_180 =
      false;  ///< 底盘 x/y 指令 180° 反向标志 / Flip chassis x/y by 180 deg

  // 保鲜超时参数 / Freshness timeouts
  uint32_t ctrl_sync_timeout_ms =
      100U;                       ///< 跨板同步超时 (ms) / Cross-board sync timeout (ms)
  uint32_t imu_timeout_ms = 50U;  ///< 大 Yaw IMU 超时 (ms) / Big-yaw IMU timeout (ms)
  uint32_t small_yaw_timeout_ms =
      100U;  ///< 小 Yaw 相对角超时 (ms) / Small-yaw angle timeout (ms)

  // Topic 名 / Topic names
  const char* ctrl_sync_topic = "sentry_ctrl_sync";  ///< 上板同步输入 / Sync input topic
  const char* chassis_cmd_in_topic =
      "chassis_cmd";  ///< 上板底盘指令输入 / Raw chassis cmd input
  const char* chassis_cmd_out_topic =
      "chassis_cmd_shaped";  ///< 整形后底盘指令输出 / Shaped chassis cmd output
  const char* small_yaw_topic =
      "small_yaw_angle";  ///< 小 Yaw 相对角输入 / Small-yaw relative angle
  const char* big_yaw_euler_topic =
      "big_yaw_euler";  ///< 大 Yaw 欧拉角输入 / Big-yaw Euler input
  const char* big_yaw_gyro_topic =
      "big_yaw_gyro";  ///< 大 Yaw 角速度输入 / Big-yaw gyro input
  const char* yaw_angle_topic =
      "yawmotor_angle";  ///< 大 Yaw 相对角发布 / Relative yaw output
  const char* pit_angle_topic =
      "pitchmotor_angle";  ///< 占位零 Pitch 发布 / Zero pitch output
  const char* base_status_topic =
      "turtle_base_status";  ///< 下板状态反馈发布 / Base status output

  uint32_t task_stack_depth = 2048U;  ///< 主环线程栈深度 / Control thread stack depth
  LibXR::Thread::Priority thread_priority =
      LibXR::Thread::Priority::HIGH;  ///< 主环线程优先级 / Control thread priority
};

/**
 * @brief 2027 新龟哨下板控制模块（1 kHz 主环）。
 *        Lower-board big yaw controller and ChassisMode relay to Chassis<Omni>.
 */
class TurtleBase
{
 public:
  using Param = TurtleBaseParam;  ///< 配置参数类型别名 Configuration parameter type alias

  /**
   * @brief 构造 TurtleBase，注册跨板/底盘/IMU Topic 并启动 1 kHz 控制线程。
   *        Construct TurtleBase, register topics, and launch the 1 kHz control thread.
   *
   * @param motor_big_yaw 大 Yaw 电机（DM4310）接口引用。
   *                      Reference to the big-yaw DM motor.
   * @param chassis 全向轮底盘模块引用。
   *                Reference to the Chassis<Omni> controller.
   * @param param 控制器、超时与 Topic 配置参数。
   *              Controller, timeout, and topic configuration parameters.
   */
  TurtleBase(Motor& motor_big_yaw, Chassis<Omni>& chassis, const Param& param = {})
      : motor_big_yaw_(motor_big_yaw),
        chassis_(chassis),
        param_(param),
        pid_big_follow_(param.pid_big_follow),
        pid_big_angle_(param.pid_big_angle),
        pid_big_omega_(param.pid_big_omega),
        topic_ctrl_sync_(LibXR::Topic::CreateTopic<TurtleSentry::SentryCtrlSync>(
            param.ctrl_sync_topic)),
        topic_small_yaw_(LibXR::Topic::CreateTopic<float>(param.small_yaw_topic)),
        topic_big_euler_(LibXR::Topic::CreateTopic<LibXR::EulerAngle<float>>(
            param.big_yaw_euler_topic)),
        topic_big_gyro_(LibXR::Topic::CreateTopic<Eigen::Matrix<float, 3, 1>>(
            param.big_yaw_gyro_topic)),
        topic_yaw_angle_(LibXR::Topic::CreateTopic<float>(param.yaw_angle_topic)),
        topic_pit_angle_(LibXR::Topic::CreateTopic<float>(param.pit_angle_topic)),
        topic_base_status_(LibXR::Topic::CreateTopic<TurtleSentry::TurtleBaseStatus>(
            param.base_status_topic)),
        topic_chassis_cmd_in_(
            LibXR::Topic::CreateTopic<CMD::ChassisCMD>(param.chassis_cmd_in_topic)),
        topic_chassis_cmd_out_(
            LibXR::Topic::CreateTopic<CMD::ChassisCMD>(param.chassis_cmd_out_topic))
  {
    thread_.Create(this, ThreadFunc, "turtle_base", param_.task_stack_depth,
                   param_.thread_priority);
  }

  TurtleBase(const TurtleBase&) = delete;
  TurtleBase& operator=(const TurtleBase&) = delete;

  /**
   * @brief 监控周期空钩子，满足模块框架接口约定。
   *        Periodic monitor hook (no-op placeholder for module interface compatibility).
   */
  void OnMonitor() {}

 private:
  /**
   * @brief 控制线程内部运行时状态快照。
   *        Internal runtime state tracked across iterations of the control loop.
   */
  struct LoopState
  {
    LibXR::MicrosecondTimestamp last_step_us =
        0U;  ///< 上次控制步时间戳 (us) Timestamp of previous control step (us)
    LibXR::MicrosecondTimestamp last_sync_us =
        0U;  ///< 最近收到有效跨板同步的时间戳 (us) Timestamp of last valid sync frame
             ///< (us)
    LibXR::MicrosecondTimestamp last_small_yaw_us =
        0U;  ///< 最近收到小 Yaw 相对角的时间戳 (us) Timestamp of last small-yaw angle
             ///< (us)
    LibXR::MicrosecondTimestamp last_big_euler_us =
        0U;  ///< 最近收到大 Yaw 欧拉角的时间戳 (us) Timestamp of last big-yaw Euler
             ///< sample (us)
    LibXR::MicrosecondTimestamp last_big_gyro_us =
        0U;  ///< 最近收到大 Yaw 角速度的时间戳 (us) Timestamp of last big-yaw gyro sample
             ///< (us)
    LibXR::MicrosecondTimestamp last_status_pub_us =
        0U;  ///< 上次发布下板状态的时间戳 (us) Timestamp of last base status publish (us)
    LibXR::MicrosecondTimestamp last_cmd_pub_us =
        0U;  ///< 上次发布整形底盘指令的时间戳 (us) Timestamp of last shaped chassis cmd
             ///< publish (us)

    bool has_sync =
        false;  ///< 是否已收到有效跨板同步帧 Whether valid sync data has arrived
    bool has_small_yaw =
        false;  ///< 是否已收到有效小 Yaw 相对角 Whether valid small-yaw angle has arrived
    bool has_big_euler = false;  ///< 是否已收到有效大 Yaw 欧拉角 Whether valid big-yaw
                                 ///< Euler sample has arrived
    bool has_big_gyro = false;   ///< 是否已收到有效大 Yaw 角速度 Whether valid big-yaw
                                 ///< gyro sample has arrived
    bool has_chassis_cmd_edge = false;  ///< 是否有未发布的底盘指令边沿更新 Whether a new
                                        ///< chassis command edge is pending

    bool link_was_fresh = false;        ///< 上一拍跨板链路是否处于保鲜状态 Whether
                                        ///< upper-to-lower sync link was fresh previously
    uint8_t last_chassis_mode = 0xFFU;  ///< 上次下发给 Chassis<Omni> 的模式值 Last
                                        ///< chassis mode sent to Chassis<Omni>
    TurtleSentry::BigYawMode prev_big_mode =
        TurtleSentry::BigYawMode::RELAX;  ///< 上一拍大 Yaw 运行模式 Previous BigYawMode
    float big_target_yaw = 0.0f;          ///< HOLD 模式锁定的大 Yaw 惯性目标角 (rad) Held
                                          ///< inertial yaw setpoint in HOLD mode (rad)
    float big_lock_rel_sp = 0.0f;  ///< LOCK_ZERO 斜坡位置设定点 (rad) Ramped relative
                                   ///< position setpoint in LOCK_ZERO (rad)
    float big_lock_vel_sp = 0.0f;  ///< LOCK_ZERO 斜坡速度设定点 (rad/s) Ramped relative
                                   ///< velocity setpoint in LOCK_ZERO (rad/s)
    float big_lock_int = 0.0f;  ///< LOCK_ZERO 抗饱和积分项状态 (N·m) Anti-windup integral
                                ///< term in LOCK_ZERO (N·m)
    float shrink_omega_sp =
        0.0f;  ///< LOCK_ZERO 下整形后的底盘旋转角速度 (rad/s) Rate-limited chassis spin
               ///< setpoint in LOCK_ZERO (rad/s)
    uint32_t hold_settle_acc_ms =
        0U;  ///< HOLD/LOCK_ZERO 静止稳态确认计时 (ms) Accumulated settle time for
             ///< HOLD/LOCK_ZERO (ms)
    uint8_t hold_ack_seq =
        0U;  ///< 已确认稳态回显的 hold_seq 序号 Confirmed hold_seq echoed to upper board
    bool lock_valid_now = false;  ///< 大 Yaw 相对零位锁定当前是否稳定有效 Whether
                                  ///< zero-lock is currently settled and valid

    TurtleSentry::SentryCtrlSync
        sync_data{};  ///< 最新缓存的上板同步帧 Latest cached upper-board sync snapshot
    CMD::ChassisCMD
        chassis_cmd_in{};  ///< 最新缓存的原始底盘指令 Latest cached raw chassis command
    float small_yaw_angle = 0.0f;  ///< 最新缓存的小 Yaw 相对角 (rad) Latest cached
                                   ///< small-yaw relative angle (rad)
    LibXR::EulerAngle<float>
        big_euler{};  ///< 最新缓存的大 Yaw 欧拉角 Latest cached big-yaw Euler angles
    Eigen::Matrix<float, 3, 1> big_gyro{
        0.0f, 0.0f, 0.0f};  ///< 最新缓存的大 Yaw 角速度 Latest cached big-yaw gyro vector
    TurtleSentry::TurtleBaseStatus
        last_pub_status{};  ///< 上一次发布的下板状态快照 Snapshot of last published
                            ///< TurtleBaseStatus
  };

  /**
   * @brief 将角度规范化到 [-pi, pi] 区间。
   *        Wrap an angle into the [-pi, pi] interval.
   *
   * @param angle 输入角度 (rad)。
   *              Input angle (rad).
   * @return 规范化后的角度 (rad)。
   *         Wrapped angle (rad).
   */
  static float WrapPi(float angle) { return TurtleSentry::WrapPi(angle); }

  /**
   * @brief 静态线程入口，转发至实例主控循环 RunLoop()。
   *        Static thread entry point forwarding to the instance RunLoop().
   *
   * @param self TurtleBase 实例指针。
   *             Pointer to the TurtleBase instance.
   */
  static void ThreadFunc(TurtleBase* self) { self->RunLoop(); }

  /**
   * @brief 递增重授权挑战纪元号（跳过 0，65535 回绕到 1）。
   *        Increment the re-auth challenge epoch, skipping 0 on wrap-around.
   *
   * @param cur 当前纪元号。
   *            Current epoch value.
   * @return 下一个非零纪元号。
   *         Next non-zero epoch value.
   */
  static uint16_t NextEpoch(uint16_t cur)
  {
    return static_cast<uint16_t>((cur == 65535U) ? 1U : (cur + 1U));
  }

  /**
   * @brief 将力矩指令封装为 MODE_TORQUE 控制帧并通过 DM 状态机下发。
   *        Wrap a torque command into MODE_TORQUE and drive the DM motor via its state
   * machine.
   *
   * @param motor DM 电机接口引用。
   *              Reference to the DM motor.
   * @param fb 电机反馈数据。
   *           Current motor feedback.
   * @param torque_cmd 目标输出力矩指令 (N·m)。
   *                   Target torque command (N·m).
   * @param pid_ang 外环角度 PID（失能或清错时复位）。
   *                Outer angle PID controller (reset on disable or fault clear).
   * @param pid_vel 内环速度 PID（失能或清错时复位）。
   *                Inner velocity PID controller (reset on disable or fault clear).
   */
  static void DriveDMMotor(Motor& motor, const Motor::Feedback& fb, float torque_cmd,
                           LibXR::PID<float>& pid_ang, LibXR::PID<float>& pid_vel)
  {
    Motor::MotorCmd cmd{};
    cmd.mode = Motor::ControlMode::MODE_TORQUE;
    cmd.torque = torque_cmd;
    TurtleSentry::DriveDMMotorCmd(motor, fb, cmd, pid_ang, pid_vel);
  }

  /**
   * @brief 计算本控制周期的时间步长并对异常值限幅为 1 ms。
   *        Compute control step dt and clamp invalid/out-of-range intervals to 1 ms.
   *
   * @param now_us 当前微秒时间戳。
   *               Current microsecond timestamp.
   * @param last_step_us 上一步微秒时间戳（将在函数内更新为 now_us）。
   *                     Previous step timestamp (updated in-place to now_us).
   * @return 有效时间步长 (s)。
   *         Valid step duration (s).
   */
  static float ComputeDt(LibXR::MicrosecondTimestamp now_us,
                         LibXR::MicrosecondTimestamp& last_step_us)
  {
    float dt = (now_us - last_step_us).ToSecondf();
    last_step_us = now_us;
    if (!std::isfinite(dt) || (dt <= 0.0f) || (dt > 0.05f))
    {
      return 0.001f;
    }
    return dt;
  }

  /**
   * @brief 轮询跨板同步、小 Yaw 角、大 Yaw IMU 与底盘指令话题并校验有限性。
   *        Poll async topic subscribers for sync, small yaw, big-yaw IMU, and chassis
   * commands with finiteness checks.
   *
   * @param now_us 当前微秒时间戳。
   *               Current microsecond timestamp.
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   * @param sync_sub 跨板同步帧订阅器。
   *                 Subscriber for SentryCtrlSync topic.
   * @param small_yaw_sub 小 Yaw 相对角订阅器。
   *                      Subscriber for small-yaw relative angle topic.
   * @param big_euler_sub 大 Yaw 欧拉角订阅器。
   *                      Subscriber for big-yaw Euler angle topic.
   * @param big_gyro_sub 大 Yaw 角速度订阅器。
   *                     Subscriber for big-yaw gyroscope topic.
   * @param chassis_cmd_sub 原始底盘指令订阅器。
   *                        Subscriber for raw chassis command topic.
   */
  void PollInputs(LibXR::MicrosecondTimestamp now_us, LoopState& state,
                  LibXR::Topic::ASyncSubscriber<TurtleSentry::SentryCtrlSync>& sync_sub,
                  LibXR::Topic::ASyncSubscriber<float>& small_yaw_sub,
                  LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>>& big_euler_sub,
                  LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>>& big_gyro_sub,
                  LibXR::Topic::ASyncSubscriber<CMD::ChassisCMD>& chassis_cmd_sub)
  {
    if (sync_sub.Available())
    {
      // 跨板同步帧以 state_seq != 0 判定有效并刷新同步时间戳
      // Accept SentryCtrlSync when state_seq != 0 and refresh sync freshness timestamp
      state.sync_data = sync_sub.GetData();
      state.has_sync = (state.sync_data.state_seq != 0U);
      if (state.has_sync)
      {
        state.last_sync_us = now_us;
      }
      sync_sub.StartWaiting();
    }
    if (small_yaw_sub.Available())
    {
      // 仅采纳有限的小 Yaw 相对角，丢弃 NaN/Inf 脏帧
      // Accept small-yaw relative angle only if finite
      state.small_yaw_angle = small_yaw_sub.GetData();
      if (std::isfinite(state.small_yaw_angle))
      {
        state.has_small_yaw = true;
        state.last_small_yaw_us = now_us;
      }
      small_yaw_sub.StartWaiting();
    }
    if (big_euler_sub.Available())
    {
      // 仅采纳三轴全有限的大 Yaw 欧拉角
      // Accept big-yaw Euler sample only when all axes are finite
      state.big_euler = big_euler_sub.GetData();
      if (std::isfinite(state.big_euler.Yaw()) &&
          std::isfinite(state.big_euler.Pitch()) && std::isfinite(state.big_euler.Roll()))
      {
        state.has_big_euler = true;
        state.last_big_euler_us = now_us;
      }
      big_euler_sub.StartWaiting();
    }
    if (big_gyro_sub.Available())
    {
      // 仅采纳三轴全有限的大 Yaw 陀螺仪角速度
      // Accept big-yaw gyro sample only when all axes are finite
      state.big_gyro = big_gyro_sub.GetData();
      if (std::isfinite(state.big_gyro.x()) && std::isfinite(state.big_gyro.y()) &&
          std::isfinite(state.big_gyro.z()))
      {
        state.has_big_gyro = true;
        state.last_big_gyro_us = now_us;
      }
      big_gyro_sub.StartWaiting();
    }
    if (chassis_cmd_sub.Available())
    {
      // 缓存原始底盘指令并标记边沿待发布 / Cache raw chassis cmd and flag edge publish
      state.chassis_cmd_in = chassis_cmd_sub.GetData();
      state.has_chassis_cmd_edge = true;
      chassis_cmd_sub.StartWaiting();
    }
  }

  /**
   * @brief 在跨板同步链路从保鲜转为超时失联时递增重授权纪元 auth_epoch_。
   *        Increment auth_epoch_ on fresh-to-stale transition of the cross-board sync
   * link.
   *
   * @param sync_fresh 跨板同步数据当前是否保鲜。
   *                   Whether upper-board sync data is currently fresh.
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   */
  void UpdateAuthEpoch(bool sync_fresh, LoopState& state)
  {
    // 跨板链路从保鲜转为超时失联时递增 auth_epoch_，强制重连后由上板回显确认防重放
    // Increment auth_epoch_ on fresh-to-stale transition so upper board must re-ack on
    // recovery
    if (!sync_fresh)
    {
      if (state.link_was_fresh)
      {
        auth_epoch_ = NextEpoch(auth_epoch_);
        state.link_was_fresh = false;
      }
    }
    else
    {
      state.link_was_fresh = true;
    }
  }

  /**
   * @brief 执行 HOLD 模式：锁住当前大 Yaw 惯性角并在静止稳态后回显 hold_seq。
   *        Execute HOLD mode: regulate inertial big yaw and echo hold_seq once settled.
   *
   * @param dt 控制周期步长 (s)。
   *           Control step duration (s).
   * @param fb_big 大 Yaw 电机反馈数据。
   *               Big-yaw motor feedback data.
   * @param big_ins_yaw 大 Yaw 当前惯性 Yaw 角 (rad)。
   *                    Current big-yaw inertial yaw angle (rad).
   * @param big_ins_gyro_z 大 Yaw 当前惯性 Z 轴角速度 (rad/s)。
   *                       Current big-yaw inertial Z angular velocity (rad/s).
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   */
  void StepHoldMode(float dt, const Motor::Feedback& fb_big, float big_ins_yaw,
                    float big_ins_gyro_z, LoopState& state)
  {
    // HOLD 模式：惯性系锁住切入时的 big_target_yaw，角速度静止满 hold_settle_ms 后回显
    // hold_seq HOLD mode: lock inertial yaw; echo hold_seq once |gyro_z| stays within
    // hold_vel_tol for hold_settle_ms
    if (std::fabs(big_ins_gyro_z) <= param_.hold_vel_tol)
    {
      if (state.hold_settle_acc_ms < param_.hold_settle_ms)
      {
        state.hold_settle_acc_ms += 1U;
      }
      if ((state.hold_settle_acc_ms >= param_.hold_settle_ms) &&
          (state.sync_data.hold_seq != 0U))
      {
        state.hold_ack_seq = state.sync_data.hold_seq;
      }
    }
    else
    {
      state.hold_settle_acc_ms = 0U;
    }
    const float omega_sp =
        pid_big_angle_.Calculate(state.big_target_yaw, big_ins_yaw, dt);
    const float torque_cmd = pid_big_omega_.Calculate(omega_sp, big_ins_gyro_z, dt);
    DriveDMMotor(motor_big_yaw_, fb_big, torque_cmd, pid_big_angle_, pid_big_omega_);
  }

  /**
   * @brief 执行 DIRECT 模式：跟踪上板下发的世界系绝对角目标。
   *        Execute DIRECT mode: track the world-frame big-yaw target from the upper
   * board.
   *
   * @param dt 控制周期步长 (s)。
   *           Control step duration (s).
   * @param fb_big 大 Yaw 电机反馈数据。
   *               Big-yaw motor feedback data.
   * @param big_ins_yaw 大 Yaw 当前惯性 Yaw 角 (rad)。
   *                    Current big-yaw inertial yaw angle (rad).
   * @param big_ins_gyro_z 大 Yaw 当前惯性 Z 轴角速度 (rad/s)。
   *                       Current big-yaw inertial Z angular velocity (rad/s).
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   */
  void StepDirectMode(float dt, const Motor::Feedback& fb_big, float big_ins_yaw,
                      float big_ins_gyro_z, LoopState& state)
  {
    // DIRECT 模式：串级 PID 跟踪上板下发的世界系绝对角目标（非有限时回退保持当前角）
    // DIRECT mode: cascade PID tracking upper-board world yaw setpoint (fallback to
    // current yaw)
    state.hold_ack_seq = 0U;
    const float target = std::isfinite(state.sync_data.big_yaw_target)
                             ? state.sync_data.big_yaw_target
                             : big_ins_yaw;
    const float omega_sp = pid_big_angle_.Calculate(target, big_ins_yaw, dt);
    const float torque_cmd = pid_big_omega_.Calculate(omega_sp, big_ins_gyro_z, dt);
    DriveDMMotor(motor_big_yaw_, fb_big, torque_cmd, pid_big_angle_, pid_big_omega_);
  }

  /**
   * @brief 执行 LOCK_ZERO 模式：相对底盘零位斜坡锁死、底盘角加速度前馈及稳态确认。
   *        Execute LOCK_ZERO mode: ramp-lock big yaw to chassis zero with spin accel FF
   * and lock confirmation.
   *
   * @param dt 控制周期步长 (s)。
   *           Control step duration (s).
   * @param sync_fresh 跨板同步数据当前是否保鲜。
   *                   Whether upper-board sync data is currently fresh.
   * @param big_ok 大 Yaw 电机反馈是否在线有效。
   *               Whether big-yaw motor feedback is valid.
   * @param fb_big 大 Yaw 电机反馈数据。
   *               Big-yaw motor feedback data.
   * @param big_yaw_rel 大 Yaw 相对底盘零位的当前机械角 (rad)。
   *                    Current big-yaw angle relative to chassis zero (rad).
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   */
  void StepLockZeroMode(float dt, bool sync_fresh, bool big_ok,
                        const Motor::Feedback& fb_big, float big_yaw_rel,
                        LoopState& state)
  {
    // LOCK_ZERO 模式（缩头/伸展防撞零位锁定）：
    // 1) 双窗滞回判定锁定有效：初锁要求 |big_yaw_rel| <= 0.06 rad 且静止 hold_settle_ms；
    //    锁稳后放宽至 lock_hold_tol_angle/vel，避免底盘旋转扰动误清零回显
    // 1) Two-window hysteresis for lock validity: tight entry gate -> wider hold gate
    // during spin 实测 fb_big.omega 本身即输出轴角速度 (1x)，不再除以 big_yaw_ratio
    const float big_rel_omega = fb_big.omega;
    const bool motor_holding = big_ok && (fb_big.state == 1U) && (fb_big.temp <= 90.0f);
    if (!state.lock_valid_now)
    {
      if (motor_holding && (std::fabs(big_yaw_rel) <= 0.06f) &&
          (std::fabs(big_rel_omega) <= param_.hold_vel_tol))
      {
        if (state.hold_settle_acc_ms < param_.hold_settle_ms)
        {
          state.hold_settle_acc_ms += 1U;
        }
        if (state.hold_settle_acc_ms >= param_.hold_settle_ms)
        {
          state.lock_valid_now = true;
          if (state.sync_data.hold_seq != 0U)
          {
            state.hold_ack_seq = state.sync_data.hold_seq;
          }
        }
      }
      else
      {
        state.hold_settle_acc_ms = 0U;
        state.hold_ack_seq = 0U;
      }
    }
    else if (motor_holding && (std::fabs(big_yaw_rel) <= param_.lock_hold_tol_angle) &&
             (std::fabs(big_rel_omega) <= param_.lock_hold_tol_vel))
    {
      if (state.sync_data.hold_seq != 0U)
      {
        state.hold_ack_seq = state.sync_data.hold_seq;
      }
    }
    else
    {
      state.hold_settle_acc_ms = 0U;
      state.lock_valid_now = false;
      state.hold_ack_seq = 0U;
    }

    // 2) LOCK_ZERO
    // 下底盘旋转角速度/角加速度规划：仅在锁稳后放行底盘旋转并计算实际角加速度 2) Spin
    // rate & acceleration planner: allow chassis rotation only after lock_valid_now
    const float prev_shrink_omega_sp = state.shrink_omega_sp;
    const float raw_z = (sync_fresh && (state.sync_data.chassis_mode != 0U) &&
                         state.lock_valid_now && std::isfinite(state.chassis_cmd_in.z))
                            ? std::clamp(state.chassis_cmd_in.z, -1.0f, 1.0f)
                            : 0.0f;
    const float desired_omega_c = raw_z * param_.shrink_chassis_omega_max;
    const float max_d_omega = param_.shrink_chassis_alpha_max * dt;
    state.shrink_omega_sp +=
        std::clamp(desired_omega_c - state.shrink_omega_sp, -max_d_omega, max_d_omega);
    const float shrink_alpha_applied =
        (state.shrink_omega_sp - prev_shrink_omega_sp) / dt;

    // 3) 相对零位平滑斜坡轨迹规划（限制位置引导速度与加速度）
    // 3) Smooth relative-zero approach trajectory (rate & accel limited)
    const float dist_to_zero = -state.big_lock_rel_sp;
    const float desired_v_ref = std::clamp(6.0f * dist_to_zero, -1.5f, 1.5f);
    const float dv_max = 4.0f * dt;
    state.big_lock_vel_sp +=
        std::clamp(desired_v_ref - state.big_lock_vel_sp, -dv_max, dv_max);
    state.big_lock_rel_sp = WrapPi(state.big_lock_rel_sp + state.big_lock_vel_sp * dt);

    // 4) 零位锁死 PD + 抗饱和积分 + 底盘角加速度惯性前馈，输出限幅 [-3.5, 3.5] N·m
    // 4) Zero-lock PD + conditional anti-windup I + chassis spin-accel FF, clamped to
    // +-3.5 N*m
    const float lock_err = WrapPi(state.big_lock_rel_sp - big_yaw_rel);
    const float pd_torque =
        7.2f * lock_err + 1.2f * (state.big_lock_vel_sp - big_rel_omega);
    const float ff_torque = std::clamp(param_.shrink_alpha_ff * shrink_alpha_applied,
                                       -param_.shrink_ff_limit, param_.shrink_ff_limit);
    const float pre_sat = pd_torque + state.big_lock_int + ff_torque;
    const bool sat_hi = (pre_sat >= 3.5f) && (lock_err > 0.0f);
    const bool sat_lo = (pre_sat <= -3.5f) && (lock_err < 0.0f);
    if (motor_holding && (std::fabs(lock_err) < 0.3f) && !sat_hi && !sat_lo)
    {
      state.big_lock_int =
          std::clamp(state.big_lock_int + 1.5f * lock_err * dt, -0.6f, 0.6f);
    }
    else if (!motor_holding)
    {
      state.big_lock_int = 0.0f;
    }
    const float torque_cmd =
        std::clamp(pd_torque + state.big_lock_int + ff_torque, -3.5f, 3.5f);
    DriveDMMotor(motor_big_yaw_, fb_big, torque_cmd, pid_big_angle_, pid_big_omega_);
  }

  /**
   * @brief 执行 FOLLOW 模式：低带宽跟随小 Yaw 相对角归零。
   *        Execute FOLLOW mode: low-bandwidth follow control driving small-yaw relative
   * angle toward zero.
   *
   * @param dt 控制周期步长 (s)。
   *           Control step duration (s).
   * @param small_yaw_fresh 小 Yaw 相对角话题是否保鲜。
   *                        Whether small-yaw angle topic is fresh.
   * @param fb_big 大 Yaw 电机反馈数据。
   *               Big-yaw motor feedback data.
   * @param big_ins_gyro_z 大 Yaw 当前惯性 Z 轴角速度 (rad/s)。
   *                       Current big-yaw inertial Z angular velocity (rad/s).
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   */
  void StepFollowMode(float dt, bool small_yaw_fresh, const Motor::Feedback& fb_big,
                      float big_ins_gyro_z, LoopState& state)
  {
    // FOLLOW 伸头主从模式：小 Yaw 超出死区后生成限幅角速度设定点，内环闭环大 Yaw
    // 惯性角速度 FOLLOW mode: apply small_yaw_deadband -> slewed omega_sp -> big-yaw
    // inertial rate loop
    state.hold_ack_seq = 0U;
    float omega_sp = 0.0f;
    if (small_yaw_fresh && (std::fabs(state.small_yaw_angle) > param_.small_yaw_deadband))
    {
      omega_sp =
          std::clamp(pid_big_follow_.Calculate(
                         0.0f, -param_.big_yaw_follow_sign * state.small_yaw_angle, dt),
                     -param_.big_yaw_follow_slew, param_.big_yaw_follow_slew);
    }
    const float torque_cmd = pid_big_omega_.Calculate(omega_sp, big_ins_gyro_z, dt);
    DriveDMMotor(motor_big_yaw_, fb_big, torque_cmd, pid_big_follow_, pid_big_omega_);
  }

  /**
   * @brief 仲裁大 Yaw 安全门控、处理模式切换复位并分发至对应子模式控制器。
   *        Arbitrate big-yaw safety gates, handle mode transition resets, and step the
   * active mode controller.
   *
   * @param dt 控制周期步长 (s)。
   *           Control step duration (s).
   * @param sync_fresh 跨板同步数据是否保鲜。
   *                   Whether upper-board sync data is fresh.
   * @param big_imu_fresh 大 Yaw IMU 数据是否保鲜。
   *                      Whether big-yaw IMU data is fresh.
   * @param small_yaw_fresh 小 Yaw 相对角话题是否保鲜。
   *                        Whether small-yaw angle topic is fresh.
   * @param big_ok 大 Yaw 电机反馈是否在线有效。
   *               Whether big-yaw motor feedback is valid.
   * @param fb_big 大 Yaw 电机反馈数据。
   *               Big-yaw motor feedback data.
   * @param big_yaw_rel 大 Yaw 相对底盘零位的当前机械角 (rad)。
   *                    Current big-yaw angle relative to chassis zero (rad).
   * @param big_ins_yaw 大 Yaw 当前惯性 Yaw 角 (rad)。
   *                    Current big-yaw inertial yaw angle (rad).
   * @param big_ins_gyro_z 大 Yaw 当前惯性 Z 轴角速度 (rad/s)。
   *                       Current big-yaw inertial Z angular velocity (rad/s).
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   * @return 经过安全降级仲裁后实际执行的大 Yaw 模式。
   *         Effective BigYawMode after safety gating.
   */
  TurtleSentry::BigYawMode StepBigYawControl(float dt, bool sync_fresh,
                                             bool big_imu_fresh, bool small_yaw_fresh,
                                             bool big_ok, const Motor::Feedback& fb_big,
                                             float big_yaw_rel, float big_ins_yaw,
                                             float big_ins_gyro_z, LoopState& state)
  {
    // 安全降级仲裁：跨板同步超时、电机离线或非 LOCK_ZERO 模式下大 Yaw IMU 超时均回落
    // RELAX Safety arbitration: drop to RELAX on sync timeout, motor offline, or IMU loss
    // outside LOCK_ZERO
    auto big_mode =
        sync_fresh ? static_cast<TurtleSentry::BigYawMode>(state.sync_data.big_yaw_mode)
                   : TurtleSentry::BigYawMode::RELAX;
    if (!big_ok || (!big_imu_fresh && (big_mode != TurtleSentry::BigYawMode::LOCK_ZERO)))
    {
      big_mode = TurtleSentry::BigYawMode::RELAX;
    }

    if (big_mode == TurtleSentry::BigYawMode::RELAX)
    {
      // 失能清理：释放 DM4310 并清零全部 PID 与锁定/握手状态
      // RELAX cleanup: disable motor torque and clear PIDs and lock/handshake state
      motor_big_yaw_.Relax();
      pid_big_follow_.Reset();
      pid_big_angle_.Reset();
      pid_big_omega_.Reset();
      state.big_lock_vel_sp = 0.0f;
      state.big_lock_int = 0.0f;
      state.hold_settle_acc_ms = 0U;
      state.hold_ack_seq = 0U;
      state.lock_valid_now = false;
      state.prev_big_mode = TurtleSentry::BigYawMode::RELAX;
      return big_mode;
    }

    if (big_mode != state.prev_big_mode)
    {
      // 模式切换沿：复位串级 PID 并以当前惯性角/相对角初始化目标设定点，实现无冲击切换
      // Mode edge: reset PIDs and initialize HOLD/LOCK_ZERO setpoints from current angles
      pid_big_follow_.Reset();
      pid_big_angle_.Reset();
      pid_big_omega_.Reset();
      state.big_target_yaw = big_ins_yaw;
      state.big_lock_rel_sp = big_yaw_rel;
      state.big_lock_vel_sp = 0.0f;
      state.big_lock_int = 0.0f;
      state.hold_settle_acc_ms = 0U;
      state.lock_valid_now = false;
      if ((big_mode != TurtleSentry::BigYawMode::HOLD) &&
          (big_mode != TurtleSentry::BigYawMode::LOCK_ZERO))
      {
        state.hold_ack_seq = 0U;
      }
      state.prev_big_mode = big_mode;
    }

    if (big_mode != TurtleSentry::BigYawMode::LOCK_ZERO)
    {
      state.lock_valid_now = false;
    }

    switch (big_mode)
    {
      case TurtleSentry::BigYawMode::HOLD:
        StepHoldMode(dt, fb_big, big_ins_yaw, big_ins_gyro_z, state);
        break;
      case TurtleSentry::BigYawMode::DIRECT:
        StepDirectMode(dt, fb_big, big_ins_yaw, big_ins_gyro_z, state);
        break;
      case TurtleSentry::BigYawMode::LOCK_ZERO:
        StepLockZeroMode(dt, sync_fresh, big_ok, fb_big, big_yaw_rel, state);
        break;
      case TurtleSentry::BigYawMode::FOLLOW:
      default:
        StepFollowMode(dt, small_yaw_fresh, fb_big, big_ins_gyro_z, state);
        break;
    }
    return big_mode;
  }

  /**
   * @brief 整形并发布底盘控制指令，同时按边沿变化向 Chassis<Omni> 转发模式事件。
   *        Shape and publish chassis commands, and relay mode changes to Chassis<Omni>.
   *
   * @param now_us 当前微秒时间戳。
   *               Current microsecond timestamp.
   * @param sync_fresh 跨板同步数据是否保鲜。
   *                   Whether upper-board sync data is fresh.
   * @param big_mode 当前实际执行的大 Yaw 模式。
   *                 Currently active BigYawMode.
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   */
  void DispatchChassisCmd(LibXR::MicrosecondTimestamp now_us, bool sync_fresh,
                          TurtleSentry::BigYawMode big_mode, LoopState& state)
  {
    // 依据同步保鲜状态提取上板请求底盘模式 (0=RELAX, 1=INDEPENDENT, 2=ROTOR, 3=FOLLOW)
    // Extract requested ChassisMode when sync is fresh, else force RELAX (0)
    uint8_t target_chassis_mode = sync_fresh ? state.sync_data.chassis_mode : 0U;
    CMD::ChassisCMD cmd_out = state.chassis_cmd_in;
    // 安装方向旋转 180° 补偿：对平移指令 x/y 取反，旋转 z 保持右手系正方向不变
    // 180-deg inverted-mount compensation: negate translation x/y while preserving yaw
    // sign z
    if (param_.chassis_cmd_flip_180)
    {
      cmd_out.x = -cmd_out.x;
      cmd_out.y = -cmd_out.y;
    }
    if (big_mode == TurtleSentry::BigYawMode::LOCK_ZERO)
    {
      // LOCK_ZERO 期间将 Chassis<Omni> 切至 INDEPENDENT (1) 并由 shrink_omega_sp 直接规划
      // z 轴旋转速率， 随后以 5 ms / 边沿节拍发布 chassis_cmd_shaped 供 Omni 执行 4
      // 轮逆解与 PowerControl 限功率闭环 In LOCK_ZERO: force Chassis<Omni> to INDEPENDENT
      // (1) with shaped z spin rate at 5 ms / edge rate
      target_chassis_mode =
          (sync_fresh && (state.sync_data.chassis_mode != 0U)) ? 1U : 0U;
      cmd_out.z = std::clamp(
          state.shrink_omega_sp / std::max(param_.chassis_max_omega, 0.1f), -1.0f, 1.0f);
      if (state.has_chassis_cmd_edge ||
          ((now_us - state.last_cmd_pub_us).ToMillisecond() >= 5U))
      {
        topic_chassis_cmd_out_.Publish(cmd_out, now_us);
        state.last_cmd_pub_us = now_us;
        state.has_chassis_cmd_edge = false;
      }
    }
    else
    {
      // 常规模式透传原始 z 并按 10 ms / 边沿节拍发布 chassis_cmd_shaped 至 Chassis<Omni>
      // Normal modes: pass through cmd_out at 10 ms / edge rate to Chassis<Omni>
      state.shrink_omega_sp = 0.0f;
      if (state.has_chassis_cmd_edge ||
          ((now_us - state.last_cmd_pub_us).ToMillisecond() >= 10U))
      {
        topic_chassis_cmd_out_.Publish(cmd_out, now_us);
        state.last_cmd_pub_us = now_us;
        state.has_chassis_cmd_edge = false;
      }
    }

    // 模式变化沿转发给 Chassis<Omni>（4 轮全向逆解、PowerControl 功率限制与 M3508
    // 速度闭环在 Omni 内执行） Forward ChassisMode edge to Chassis<Omni> (4-omni IK,
    // PowerControl, and M3508 loops run inside Omni)
    if (target_chassis_mode != state.last_chassis_mode)
    {
      chassis_.EventHandler(target_chassis_mode);
      state.last_chassis_mode = target_chassis_mode;
    }
  }

  /**
   * @brief 按边沿触发或 10 ms 周期发布下板状态与挑战号回传 TurtleBaseStatus。
   *        Publish TurtleBaseStatus on state edges or every 10 ms.
   *
   * @param now_us 当前微秒时间戳。
   *               Current microsecond timestamp.
   * @param big_ok 大 Yaw 电机当前是否在线有效。
   *               Whether the big-yaw motor is currently online.
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   */
  void PublishBaseStatus(LibXR::MicrosecondTimestamp now_us, bool big_ok,
                         LoopState& state)
  {
    // 组装下板状态帧：携带重授权 auth_epoch_、稳态握手 hold_ack_seq
    // 及电机在线/零位锁定标志 Build TurtleBaseStatus (bullet_count fixed at 0 since
    // feeder runs on TurtleHead)
    TurtleSentry::TurtleBaseStatus status_now{};
    status_now.auth_epoch = auth_epoch_;
    status_now.bullet_count = 0U;
    status_now.hold_ack_seq = state.hold_ack_seq;
    status_now.flags =
        (big_ok ? TurtleSentry::TurtleBaseStatus::FLAG_BIG_YAW_ONLINE : 0U) |
        (state.lock_valid_now ? TurtleSentry::TurtleBaseStatus::FLAG_LOCK_VALID : 0U);

    // 关键字段变化边沿立即发布，其余按 10 ms 周期回传给上板
    // Publish on state edge or every 10 ms to upper board
    const bool status_edge =
        (status_now.auth_epoch != state.last_pub_status.auth_epoch) ||
        (status_now.hold_ack_seq != state.last_pub_status.hold_ack_seq) ||
        (status_now.flags != state.last_pub_status.flags);
    const bool status_periodic =
        ((now_us - state.last_status_pub_us).ToMillisecond() >= 10U);
    if (status_edge || status_periodic)
    {
      topic_base_status_.Publish(status_now, now_us);
      state.last_pub_status = status_now;
      state.last_status_pub_us = now_us;
    }
  }

  /**
   * @brief 1 kHz 下板主控线程循环：采集同步与 IMU 数据、控制大 Yaw 并中继底盘指令。
   *        1 kHz lower-board control loop: poll sync/IMU topics, control big yaw, and
   * relay chassis commands.
   */
  void RunLoop()
  {
    LibXR::Topic::ASyncSubscriber<TurtleSentry::SentryCtrlSync> sync_sub(
        param_.ctrl_sync_topic);
    LibXR::Topic::ASyncSubscriber<float> small_yaw_sub(param_.small_yaw_topic);
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> big_euler_sub(
        param_.big_yaw_euler_topic);
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> big_gyro_sub(
        param_.big_yaw_gyro_topic);
    LibXR::Topic::ASyncSubscriber<CMD::ChassisCMD> chassis_cmd_sub(
        param_.chassis_cmd_in_topic);

    sync_sub.StartWaiting();
    small_yaw_sub.StartWaiting();
    big_euler_sub.StartWaiting();
    big_gyro_sub.StartWaiting();
    chassis_cmd_sub.StartWaiting();

    auto last_wake = LibXR::Timebase::GetMilliseconds();
    LoopState state{};
    state.last_step_us = LibXR::Timebase::GetMicroseconds();

    float zero_pit = 0.0f;
    topic_pit_angle_.Publish(zero_pit);

    while (true)
    {
      const auto now_us = LibXR::Timebase::GetMicroseconds();
      PollInputs(now_us, state, sync_sub, small_yaw_sub, big_euler_sub, big_gyro_sub,
                 chassis_cmd_sub);
      const float dt = ComputeDt(now_us, state.last_step_us);

      // 判定跨板同步、大 Yaw IMU 与小 Yaw 相对角话题保鲜状态，失联沿递增 auth_epoch_
      // Evaluate topic freshness windows and advance auth_epoch_ on sync link loss
      const bool sync_fresh =
          state.has_sync &&
          ((now_us - state.last_sync_us).ToMillisecond() <= param_.ctrl_sync_timeout_ms);
      const bool big_imu_fresh =
          state.has_big_euler && state.has_big_gyro &&
          ((now_us - state.last_big_euler_us).ToMillisecond() <= param_.imu_timeout_ms) &&
          ((now_us - state.last_big_gyro_us).ToMillisecond() <= param_.imu_timeout_ms);
      const bool small_yaw_fresh =
          state.has_small_yaw && ((now_us - state.last_small_yaw_us).ToMillisecond() <=
                                  param_.small_yaw_timeout_ms);

      UpdateAuthEpoch(sync_fresh, state);

      // 更新大 Yaw DM4310 反馈并换算 4:1 减速后的相对底盘机械角，供 LOCK_ZERO 与 Omni
      // 跟随使用 Update big-yaw DM4310 feedback and publish 4:1 reduced relative angle
      // for Omni follow
      const bool big_ok = (motor_big_yaw_.Update() == LibXR::ErrorCode::OK);
      const auto& fb_big = motor_big_yaw_.GetFeedback();
      float big_yaw_rel =
          WrapPi((fb_big.position - param_.big_yaw_zero) / param_.big_yaw_ratio);
      const float big_ins_yaw =
          param_.big_yaw_imu_reverse ? -state.big_euler.Yaw() : state.big_euler.Yaw();
      const float big_ins_gyro_z =
          param_.big_yaw_imu_reverse ? -state.big_gyro.z() : state.big_gyro.z();

      const auto big_mode =
          StepBigYawControl(dt, sync_fresh, big_imu_fresh, small_yaw_fresh, big_ok,
                            fb_big, big_yaw_rel, big_ins_yaw, big_ins_gyro_z, state);

      if (big_ok && std::isfinite(big_yaw_rel))
      {
        topic_yaw_angle_.Publish(big_yaw_rel, now_us);
      }

      DispatchChassisCmd(now_us, sync_fresh, big_mode, state);
      PublishBaseStatus(now_us, big_ok, state);

      LibXR::Thread::SleepUntil(last_wake, 1);
    }
  }

  Motor& motor_big_yaw_;    ///< 大 Yaw 电机（DM4310）接口引用 Big-yaw DM motor reference
  Chassis<Omni>& chassis_;  ///< 全向轮底盘模块引用 Chassis<Omni> controller reference
  Param param_;             ///< 模块配置参数 Module configuration parameters

  LibXR::PID<float> pid_big_follow_;  ///< FOLLOW 随动外环 PID FOLLOW mode outer PID
  LibXR::PID<float> pid_big_angle_;   ///< HOLD/DIRECT 角度外环 PID HOLD/DIRECT angle PID
  LibXR::PID<float> pid_big_omega_;   ///< 大 Yaw 角速度内环 PID Big-yaw angular rate PID

  LibXR::Topic topic_ctrl_sync_;  ///< 上板跨板同步订阅 Topic Upper-to-lower sync topic
  LibXR::Topic
      topic_small_yaw_;  ///< 小 Yaw 相对角订阅 Topic Small-yaw relative angle topic
  LibXR::Topic topic_big_euler_;  ///< 大 Yaw 欧拉角订阅 Topic Big-yaw Euler topic
  LibXR::Topic topic_big_gyro_;   ///< 大 Yaw 角速度订阅 Topic Big-yaw gyro topic
  LibXR::Topic
      topic_yaw_angle_;  ///< 大 Yaw 相对角发布 Topic Big-yaw relative angle output topic
  LibXR::Topic
      topic_pit_angle_;  ///< 占位零 Pitch 发布 Topic Zero pitch placeholder topic
  LibXR::Topic topic_base_status_;  ///< 下板状态回传发布 Topic Base status output topic
  LibXR::Topic
      topic_chassis_cmd_in_;  ///< 原始底盘指令订阅 Topic Raw chassis command input topic
  LibXR::Topic topic_chassis_cmd_out_;  ///< 整形底盘指令发布 Topic Shaped chassis command
                                        ///< output topic

  uint16_t auth_epoch_ =
      1U;  ///< 下板重授权挑战纪元号（非零）Lower-board re-auth challenge epoch (non-zero)

  LibXR::Thread
      thread_;  ///< 1 kHz 下板主控线程对象 1 kHz lower-board control thread object
};
