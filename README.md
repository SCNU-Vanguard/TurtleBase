# TurtleBase

## 1. 模块作用 / Purpose

`TurtleBase` 是 2027 双板架构新龟哨兵的下板控制模块，以 1 kHz 周期执行大 Yaw DM4310（4:1 减速）多模态闭环（`RELAX` / `FOLLOW` / `HOLD` / `DIRECT` / `LOCK_ZERO`），并将上板 `SentryCtrlSync` 与底盘速度指令整形后转发给 `QDU-Robomaster/Chassis<Omni>`。其中 `LOCK_ZERO` 模式通过 PD+I、零位保持容差与基于底盘角加速度的惯性前馈，在缩头/伸头旋转防撞期间将大 Yaw 稳定锁定在底盘正后零位。

`TurtleBase` is the lower-board controller for the 2027 dual-board Turtle Sentry. It drives the 4:1 big-yaw DM4310 motor across `RELAX`/`FOLLOW`/`HOLD`/`DIRECT`/`LOCK_ZERO` modes at 1 kHz, relays `ChassisMode` and 180-degree/slew-shaped `chassis_cmd` commands to `Chassis<Omni>`, and publishes `TurtleBaseStatus` with monotonic re-authorization epochs.

## 2. 构造接口 / Constructor

```cpp
TurtleBase(Motor& motor_big_yaw, Chassis<Omni>& chassis, const Param& param = {})
```

### 依赖参数 / Dependencies

- `motor_big_yaw` (`Motor&`)：大 Yaw DM4310 电机实例（须先于 `TurtleBase` 在 YAML 中声明）。 / Big-yaw DM4310 motor instance.
- `chassis` (`Chassis<Omni>&`)：全向轮底盘控制实例。 / `Chassis<Omni>` instance.

### 关键配置参数 / Key Configuration Parameters (`Param`)

- `pid_big_follow` / `pid_big_angle` / `pid_big_omega`：大 Yaw 随动/角度/角速度环 PID 参数。 / Big-yaw cascade PID parameters.
- `big_yaw_zero` / `big_yaw_ratio`：`big_yaw` 相对底盘零点编码器偏置及 `4.0f` 减速比。 / Encoder zero offset and gear ratio.
- `shrink_chassis_omega_max` / `shrink_chassis_alpha_max` / `shrink_alpha_ff`：`LOCK_ZERO` 底盘限速、角加速度整形与前馈参数。 / `LOCK_ZERO` chassis spin slew limits and acceleration feedforward.
- `chassis_cmd_flip_180`：安装方向旋转 180° 时对 `chassis_cmd` 的 `x`/`y` 反向标志。 / 180-deg `x`/`y` command flip flag.
- `ctrl_sync_timeout_ms` / `imu_timeout_ms` / `small_yaw_timeout_ms`：跨板与 IMU 保鲜超时 (ms)。 / Link and IMU timeouts.

## 3. Topic

| 方向 / Direction | 默认名称 / Default Name | 类型 / Type | 说明 / Description |
| --- | --- | --- | --- |
| Subscribe | `sentry_ctrl_sync` | `TurtleSentry::SentryCtrlSync` | 上板原子同步快照 |
| Subscribe | `chassis_cmd` | `CMD::ChassisCMD` | 原始底盘速度指令 |
| Subscribe | `small_yaw_angle` | `float` | 小 Yaw 相对角 (rad) |
| Subscribe | `big_yaw_euler` / `big_yaw_gyro` | `LibXR::EulerAngle<float>` / `Eigen::Vector3f` | 大 Yaw INS 姿态与角速度 |
| Publish | `chassis_cmd_shaped` | `CMD::ChassisCMD` | 180°/加速度整形后的底盘指令（供 `Omni` 订阅） |
| Publish | `yawmotor_angle` / `pitchmotor_angle` | `float` | 大 Yaw 相对角与占位 0 rad |
| Publish | `turtle_base_status` | `TurtleSentry::TurtleBaseStatus` | 重授权挑战 `auth_epoch` 与锁定/在线标志 |

## 4. 配置示例 / Configuration Example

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
```

## 5. 依赖与硬件 / Dependencies and Hardware

- **模块依赖 / Module dependencies**：`QDU-Robomaster/Motor@same-or-dev`、`QDU-Robomaster/Chassis@same-or-dev`、`SCNU-Vanguard/TurtleHead@same-or-dev`。
- **BSP 硬件要求 / BSP requirements**：下板 MC02 需实例化 DM4310、`Chassis<Omni>` 及 `SharedTopicFDCAN` 桥接。
