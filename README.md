# TurtleBase

## 1. 模块作用 / Purpose

`TurtleBase` 是 2027 双板架构新龟哨兵的下板控制模块，以 1 kHz 周期执行 4:1 减速比大 Yaw（DM4310）多模态闭环控制，管理与上板 `TurtleHead` 的跨板同步保鲜及重授权纪元，并将底盘模式与整形后的速度指令转发至 `QDU-Robomaster/Chassis<Omni>`。

`TurtleBase` is the lower-board controller for the 2027 dual-board Turtle Sentry. It drives the 4:1 geared DM4310 big-yaw motor at 1 kHz across its operating modes, supervises cross-board sync freshness and anti-replay re-authorization with `TurtleHead`, and forwards chassis modes and shaped velocity commands to `QDU-Robomaster/Chassis<Omni>`.

## 2. 控制路径与约定 / Control Paths and Conventions

### 跨板同步与大 Yaw 多模态控制

`PollInputs` 订阅 `sentry_ctrl_sync`、`small_yaw_angle`、`big_yaw_euler`、`big_yaw_gyro` 与 `chassis_cmd`，其中同步帧要求 `state_seq != 0`，角度与陀螺仪样本须满足有限性检查。主循环校验 `ctrl_sync_timeout_ms`、`imu_timeout_ms` 与 `small_yaw_timeout_ms` 保鲜窗口；每当跨板链路从保鲜转为超时失联时，`UpdateAuthEpoch` 递增非零 `auth_epoch_`，要求上板在 `auth_ack` 中回显新纪元以恢复同步。

`StepBigYawControl` 在跨板同步超时、大 Yaw 电机离线或非 `LOCK_ZERO` 模式下大 Yaw IMU 超时时将大 Yaw 切回 `RELAX`；每次模式切换均复位串级 PID 并锁存当前惯性角或相对角以实现无冲击过渡：

- `RELAX`：释放 DM4310 力矩并清零所有 PID 与锁定握手状态。
- `FOLLOW`：伸头主从随动模式，对 `small_yaw_angle` 施加 `small_yaw_deadband` 死区后经 `pid_big_follow_` 生成限幅目标角速度，由 `pid_big_omega_` 对 `big_ins_gyro_z` 闭环。
- `HOLD`：锁住切入时的惯性角 `big_target_yaw`，当 `big_ins_gyro_z` 连续处于 `hold_vel_tol` 内满 `hold_settle_ms` 后，向 `hold_ack_seq` 回显 `hold_seq`。
- `DIRECT`：串级 PID 跟踪上板下发的世界系绝对角目标 `big_yaw_target`（非有限值时保持当前惯性角）。
- `LOCK_ZERO`：缩头与伸头过渡期间的 180° 防撞零位锁定路径。模式直接使用电机编码器相对角 `big_yaw_rel`（按 `big_yaw_ratio = 4.0f` 折算）与 `fb_big.omega`，通过斜坡参考轨迹、`7.2 * lock_err + 1.2 * vel_err` 的 PD 项、条件抗饱和积分项 `big_lock_int` 以及基于底盘角加速度的惯性前馈 `shrink_alpha_ff * shrink_alpha_applied` 将大 Yaw 刚性锁定在相对零位，并以双窗滞回（初锁 `0.06 rad` / `hold_vel_tol`、保持 `lock_hold_tol_angle` / `lock_hold_tol_vel`）置位 `FLAG_LOCK_VALID` 与 `hold_ack_seq`。

### 底盘指令整形与状态发布

`DispatchChassisCmd` 在启用 `chassis_cmd_flip_180` 时对输入 `chassis_cmd` 的 `x` 与 `y` 分量取反以补偿 180° 反向安装。在 `LOCK_ZERO` 模式下，模块强制将 `Chassis<Omni>` 模式设为 `INDEPENDENT`（`1`；若同步离线或请求 `RELAX` 则为 `0`），仅在 `lock_valid_now` 成立时按 `shrink_chassis_omega_max` 与 `shrink_chassis_alpha_max` 规划底盘旋转角速度 `shrink_omega_sp`，归一化为 `cmd_out.z` 后以 5 ms 或边沿节拍发布 `chassis_cmd_shaped`；其余模式按 10 ms 或边沿节拍透传 `INDEPENDENT`、`ROTOR` 或 `FOLLOW` 至 `chassis_.EventHandler(...)`。下游四全向轮逆解算、`PowerControl` 功率闭环缩放与四路 M3508 速度闭环均由 `Chassis<Omni>` 执行。

`PublishBaseStatus` 按边沿变化或 10 ms 周期发布 `TurtleBaseStatus`，携带 `auth_epoch_`、`hold_ack_seq`、`FLAG_BIG_YAW_ONLINE`、`FLAG_LOCK_VALID` 以及固定为 `0` 的 `bullet_count`（新龟哨兵拨弹机构位于上板 `TurtleHead`）。

### Cross-Board Sync and Big-Yaw Modes

`PollInputs` polls `sentry_ctrl_sync` (requiring `state_seq != 0`), finite-checked `small_yaw_angle`, `big_yaw_euler`, `big_yaw_gyro`, and `chassis_cmd`. The 1 kHz loop evaluates freshness against `ctrl_sync_timeout_ms`, `imu_timeout_ms`, and `small_yaw_timeout_ms`. Whenever the sync link transitions from fresh to stale, `UpdateAuthEpoch` increments non-zero `auth_epoch_` so the upper board must acknowledge the new epoch in `auth_ack`.

`StepBigYawControl` drops big yaw to `RELAX` if sync is stale, `motor_big_yaw_` is offline, or `big_imu_fresh` is false outside `LOCK_ZERO`, and resets PIDs and latches initial setpoints on every mode transition. `RELAX` disables torque and clears lock/handshake states. `FOLLOW` applies `small_yaw_deadband` to `small_yaw_angle`, computes a slewed rate target via `pid_big_follow_`, and closes `pid_big_omega_` on `big_ins_gyro_z`. `HOLD` locks the entry `big_ins_yaw` and echoes `hold_seq` after `|big_ins_gyro_z| <= hold_vel_tol` for `hold_settle_ms`. `DIRECT` tracks `big_yaw_target` with fallback to `big_ins_yaw` if non-finite. `LOCK_ZERO` enforces chassis-zero locking using the 4:1 reduced encoder `big_yaw_rel` and `fb_big.omega`: it plans a smooth zero-approach ramp, sums PD (`7.2 * lock_err + 1.2 * vel_err`), conditional anti-windup integral `big_lock_int`, and chassis spin-acceleration feedforward `shrink_alpha_ff * shrink_alpha_applied`, and drives `FLAG_LOCK_VALID` and `hold_ack_seq` through two-window hysteresis (`0.06 rad` / `hold_vel_tol` entry, `lock_hold_tol_angle` / `lock_hold_tol_vel` hold).

### Chassis Command Shaping and Status Publishing

When `chassis_cmd_flip_180` is true, `DispatchChassisCmd` negates `x` and `y` in `chassis_cmd` to match 180-degree inverted mounting. Under `LOCK_ZERO`, it forces `Chassis<Omni>` to `INDEPENDENT` (`1`, or `0` when disabled/stale), plans slew-limited `shrink_omega_sp` (`shrink_chassis_omega_max`, `shrink_chassis_alpha_max`) only after `lock_valid_now`, normalizes `cmd_out.z` by `chassis_max_omega`, and publishes `chassis_cmd_shaped` on edges or every 5 ms. Outside `LOCK_ZERO`, it passes through `INDEPENDENT`, `ROTOR`, and `FOLLOW` modes and commands on edges or every 10 ms to `chassis_.EventHandler(...)`, leaving 4-omni inverse kinematics, `PowerControl` power limiting, and 4x M3508 speed control to `Chassis<Omni>`.

`PublishBaseStatus` publishes `TurtleBaseStatus` on state edges or every 10 ms with `auth_epoch_`, `hold_ack_seq`, `FLAG_BIG_YAW_ONLINE`, `FLAG_LOCK_VALID`, and `bullet_count` set to `0` (feeding runs on `TurtleHead`).

## 3. 构造接口 / Constructor

```cpp
TurtleBase(Motor& motor_big_yaw, Chassis<Omni>& chassis, const Param& param = {})
```

### 依赖参数 / Dependencies

- `motor_big_yaw` (`Motor&`): 大 Yaw DM4310 电机实例引用
- `chassis` (`Chassis<Omni>&`): 全向轮底盘模块实例引用（在配置中须声明于 `TurtleBase` 之前）

The constructor takes `motor_big_yaw` (DM4310 big-yaw motor), `chassis` (`Chassis<Omni>`, declared before `TurtleBase` in the configuration), and `param` (`TurtleBaseParam`).

### 配置参数 / Configuration Parameters (`Param`)

- `pid_big_follow`、`pid_big_angle`、`pid_big_omega` (`LibXR::PID<float>::Param`): 大 Yaw 随动外环、位置环与角速度内环 PID 参数
- `big_yaw_zero`、`big_yaw_ratio`、`big_yaw_follow_sign`、`small_yaw_deadband`、`big_yaw_follow_slew`、`big_yaw_imu_reverse`: 大 Yaw 编码器零偏 (`-1.557231f`)、减速比 (`4.0f`)、随动极性 (`1.0f`)、小 Yaw 死区 (`0.03f`)、随动角速率上限 (`4.0f`) 与 IMU 极性取反 (`false`)
- `hold_vel_tol`、`hold_settle_ms`、`lock_hold_tol_angle`、`lock_hold_tol_vel`: 稳态确认速度容差 (`0.12f`)、保持时长 (`40U` ms) 与锁定保持窗容差 (`1.2f` rad / `4.0f` rad/s)
- `shrink_chassis_omega_max`、`shrink_chassis_alpha_max`、`chassis_max_omega`、`shrink_alpha_ff`、`shrink_ff_limit`: `LOCK_ZERO` 底盘最大旋转角速度 (`4.0f`)、角加速度 (`10.0f`)、底盘满量程角速度 (`10.4f`) 及角加速度前馈增益与限幅 (`0.12f` / `1.5f`)
- `chassis_cmd_flip_180` (`bool`, 默认 `false`): 底盘平移指令 `x`/`y` 180° 反向标志
- `ctrl_sync_timeout_ms`、`imu_timeout_ms`、`small_yaw_timeout_ms` (`uint32_t`, 默认 `100U` / `50U` / `100U`): 跨板同步、大 Yaw IMU 与小 Yaw 相对角超时阈值 (ms)
- `task_stack_depth`、`thread_priority` (`uint32_t` / `LibXR::Thread::Priority`, 默认 `2048U` / `HIGH`): 控制线程栈深度与优先级，以及各订阅/发布 Topic 名称字段

`Param` (`TurtleBaseParam`) configures big-yaw PIDs (`pid_big_follow`, `pid_big_angle`, `pid_big_omega`), mechanical ratio and follow tuning (`big_yaw_zero`, `big_yaw_ratio`, `big_yaw_follow_sign`, `small_yaw_deadband`, `big_yaw_follow_slew`, `big_yaw_imu_reverse`), settle and `LOCK_ZERO` hysteresis bounds (`hold_vel_tol`, `hold_settle_ms`, `lock_hold_tol_angle`, `lock_hold_tol_vel`), `LOCK_ZERO` spin shaping and feedforward (`shrink_chassis_omega_max`, `shrink_chassis_alpha_max`, `chassis_max_omega`, `shrink_alpha_ff`, `shrink_ff_limit`), `chassis_cmd_flip_180`, freshness timeouts (`ctrl_sync_timeout_ms`, `imu_timeout_ms`, `small_yaw_timeout_ms`), topic names, and thread parameters (`task_stack_depth`, `thread_priority`).

## 4. Topic

| 默认名称 | 方向 / Direction | 类型 / Type | 中文说明 | Description |
| --- | --- | --- | --- | --- |
| `sentry_ctrl_sync` | Subscribe | `TurtleSentry::SentryCtrlSync` | 上板下发的跨板同步快照 | Upper-board control sync snapshot |
| `chassis_cmd` | Subscribe | `CMD::ChassisCMD` | 上板原始底盘速度指令 | Raw chassis velocity command |
| `small_yaw_angle` | Subscribe | `float` | 小 Yaw 相对角 (rad) | Small-yaw relative angle (rad) |
| `big_yaw_euler` | Subscribe | `LibXR::EulerAngle<float>` | 大 Yaw INS 欧拉角 | Big-yaw INS Euler angles |
| `big_yaw_gyro` | Subscribe | `Eigen::Matrix<float, 3, 1>` | 大 Yaw INS 角速度 (rad/s) | Big-yaw INS angular velocity (rad/s) |
| `chassis_cmd_shaped` | Publish | `CMD::ChassisCMD` | 180° 与斜坡整形后输出给 `Chassis<Omni>` 的底盘指令 | Shaped chassis command for `Chassis<Omni>` |
| `yawmotor_angle` | Publish | `float` | 大 Yaw 相对底盘零位机械角 (rad) | Big-yaw relative angle (rad) |
| `pitchmotor_angle` | Publish | `float` | 占位 0 rad Pitch 角度 | Zero-rad pitch placeholder |
| `turtle_base_status` | Publish | `TurtleSentry::TurtleBaseStatus` | 下板重授权纪元、稳态回显与在线/锁定标志 | Lower-board re-auth epoch, hold ack, and flags |

## 5. 配置示例 / Configuration Example

以下摘自下板 BSP 的 `User/sentry_chassis.yaml` 配置（经 `xrobot instance add` 生成后填入标定值）：

```yaml
modules:
  - module: SCNU-Vanguard/TurtleBase
    id: turtle_base
    args:
      - motor_big_yaw: motor_big_yaw
      - chassis: chassis
      - param:
          big_yaw_zero: 6.2915f
          big_yaw_ratio: 4.0f
          chassis_cmd_flip_180: true
          shrink_chassis_omega_max: 4.0f
          shrink_chassis_alpha_max: 10.0f
          shrink_alpha_ff: 0.12f
          chassis_cmd_out_topic: "chassis_cmd_shaped"
          # ...
```

The excerpt above comes from the lower-board BSP `User/sentry_chassis.yaml` configuration generated by `xrobot instance add` and populated with robot-specific calibration values.

## 6. 依赖与硬件 / Dependencies and Hardware

- 模块依赖：`QDU-Robomaster/Motor@same-or-dev`、`QDU-Robomaster/Chassis@same-or-dev`、`SCNU-Vanguard/TurtleHead@same-or-dev`
- 硬件要求：下板连接大 Yaw DM4310（4:1 减速机构）、由四路 M3508 与 `PowerControl` 构成的 `Chassis<Omni>` 底盘，并通过 `SCNU-Vanguard/SharedTopicFDCAN` 桥接上板 Topic

Module dependencies are `QDU-Robomaster/Motor@same-or-dev`, `QDU-Robomaster/Chassis@same-or-dev`, and `SCNU-Vanguard/TurtleHead@same-or-dev`. Hardware setup requires a 4:1 geared DM4310 big-yaw motor, a `Chassis<Omni>` drivetrain with four M3508 motors and `PowerControl`, and a `SCNU-Vanguard/SharedTopicFDCAN` cross-board bridge.
