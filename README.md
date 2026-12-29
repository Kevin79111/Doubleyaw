# Doubleyaw · LQR

本分支只支持双 Yaw，大小轴必须同时提供。大、小 Yaw 使用 LQR，Pitch 使用串级 PID。

This branch requires both yaw motors. Both yaw motors use LQR. Pitch uses cascaded PID.

## XRobot 1.0

在模块清单中使用 `Kevin79111/Doubleyaw@LQR`。以下示例中的 `cmd` 和三个电机实例应在此模块之前定义。

Request `Kevin79111/Doubleyaw@LQR`. Define `cmd` and the three motor instances before this module. The values below are an example from the default product, not universal defaults.

```yaml
modules:
  - module: Kevin79111/Doubleyaw
    id: gimbal
    args:
      - cmd: cmd
      - motor_pit: motor_pit
      - motor_yaw_small: motor_yaw
      - motor_yaw_big: motor_yaw_big
      - param:
          task_stack_depth: 1536
          pit_zero: 0.8
          small_yaw_zero: 1.8
          big_yaw_zero: 0.0
          thread_priority: LibXR::Thread::Priority::HIGH
          euler_topic_name: "gimbal_euler"
          gimbal_cmd_topic_name: "gimbal_cmd"
          pid_pit_angle: '{.k = 1.0, .p = 20.0, .i = 0.0, .d = 0.03, .i_limit = 0.0, .out_limit = 0.0, .cycle = true}'
          pid_pit_omega: '{.k = 1.0, .p = 0.3, .i = 0.0, .d = 0.0, .i_limit = 0.0, .out_limit = 0.0, .cycle = false}'
          pit_max_angle: 1.8
          pit_min_angle: 0.3
          pit_lc: 0.6
          pit_theta: 0.1
          j_pit: 0.014
          patrol_range: 455.0
          patrol_omega: 0.01
          reverse_flag: false
          gyro_topic_name: "gimbal_gyro"
```

## 接口变更 / Migration

- `motor_yaw` 改名为 `motor_yaw_small`；`motor_yaw_big` 改为必填引用，不再使用指针。两个 Yaw 电机均直接传入实例名。
- Pitch 按 FLU 约定，抬头为负。IMU 的 `Pitch()` 和 `gyro.y()`、手控输入以及自瞄的 `pit`、`pit_dot`、`pit_ddot` 均使用这一方向。Yaw LQR 的第四项为陀螺仪 Z 轴角速度减目标角速度。
- `reverse_flag` 为 `true` 表示电机正向与 FLU Pitch 同向。模块按此方向换算编码器限位和最终力矩。沿用上例的机械标定时，旧版的 `reverse_flag: true` 和 `pit_theta: -0.1` 应分别改为 `false` 和 `0.1`。
- `GetTestData()` 提供 `state_e0` 到 `state_e3`、`lqr_tau_big` 和 `lqr_tau_small`。

Rename `motor_yaw` to `motor_yaw_small` and pass `motor_yaw_big` by reference. Pitch uses FLU throughout. Nose-up is negative for `Pitch()`, `gyro.y()`, manual input and the tracking commands `pit`, `pit_dot` and `pit_ddot`. Set `reverse_flag` to `true` when positive motor motion increases FLU pitch. This sign maps both encoder limits and total torque. For the example hardware, change `reverse_flag` from `true` to `false` and `pit_theta` from −0.1 to 0.1 rad. The fourth yaw LQR state is gyro Z minus the target yaw rate. `GetTestData()` reports all four states and both yaw torque requests.

## 运行行为 / Runtime behavior

- `DoubleyawEvent` 支持 `RELAX`、`COMMON`、`AUTOPATROL` 和 `LOW_SENSITIVITY`。任务回调提交模式请求，云台线程负责切换模式、复位 PID 和控制电机。`RELAX` 至少失能三个电机一个控制周期，期间继续更新诊断数据。`small_yaw_zero` 是双 Yaw LQR 使用的小轴机械中心。
- 自动控制下，`AUTOPATROL` 每次失去跟踪时以当前 Pitch 为中心启动三角波扫描。`patrol_range` 是半幅（mrad），`patrol_omega` 是角频率（rad/ms）。上例半幅为 0.455 rad，周期约 0.628 s。
- Pitch 角度目标受电机角度限位约束，力矩由串级 PID、惯量前馈和重力补偿共同计算。

`DoubleyawEvent` supports `RELAX`, `COMMON`, `AUTOPATROL` and `LOW_SENSITIVITY`. Task callbacks request mode changes. The gimbal thread applies them, resets the PID loops and controls the motors. `RELAX` disables all three motors for at least one control cycle and keeps diagnostics available. The yaw LQR uses `small_yaw_zero` as the small joint's mechanical center.

In automatic control, `AUTOPATROL` starts a triangular sweep at the measured pitch whenever tracking is lost. `patrol_range` is the amplitude in mrad and `patrol_omega` is the angular frequency in rad/ms. The example sweeps ±0.455 rad with a period of about 0.628 s. Pitch clamps its target to the motor travel limits and computes torque from cascaded PID, inertia feedforward and gravity compensation.

### 角度发布 / Angle topics

| Topic | 方向 / Direction | 类型 / Type | 含义 / Meaning |
| --- | --- | --- | --- |
| `yawmotor_angle` | 发布 / Publish | `float` | 底盘控制角 `relative_yaw_`，即 `-big_yaw_angle_ - abs_angle_yaw_` 归一化到 `[-π, π)` rad。Helm control angle, the negative sum of both joint angles wrapped to `[-π, π)` rad. |
| `pitchmotor_angle` | 发布 / Publish | `float` | Pitch 电机相对零点的角度（rad）。Pitch motor angle relative to its zero in radians. |
| `decision_yaw`（`decision_tx` 域 / domain） | 发布 / Publish | `Doubleyaw::DecisionYawData` | 同一更新周期的两个 `float`，依次为小轴相对大轴的角度 `abs_angle_yaw_`、大轴相对底盘的角度 `big_yaw_angle_`（rad，共 8 字节）。Two floats from one update: small yaw relative to the big axis, then big yaw relative to the chassis (rad, 8 bytes total). |

`tools/` 中的旧版方案与切换说明仅供历史参考，当前接口以 `Doubleyaw.hpp` 为准。The older controller proposals and switch instructions in `tools/` are historical; `Doubleyaw.hpp` defines the current interface.

## 实机方向检查 / On-hardware yaw direction check

### 操作步骤

1. 隔离发射机构动力，固定底盘，尽量让 IMU 保持水平，保留主控和编码器反馈所需的供电。进入 `RELAX`，确认 `gimbal.current_mode_` 为 `SET_MODE_RELAX` 后再手转。使用 `sentry-0` 默认双 Yaw 配置时，DR16 右拨杆拨到顶。
2. 用与板上固件匹配的 ELF 打开 Ozone，在 **Watched Data** 中展开 `XRobotMain` 下的静态对象 `gimbal`。保持程序运行并开启实时刷新。转动时看角速度，转动前后比较角度变化。
3. 从上往下看，逆时针为正。先只转大轴，让小轴随大轴一起转且保持相对偏角基本不变。再固定大轴，只转小轴。按下表检查逆时针方向，然后顺时针各做一次，所有非零符号应反过来。

### Procedure

1. Isolate launcher power, secure the base, and keep the IMU roughly level. Keep the controller and encoder feedback powered. Enter `RELAX` and verify that `gimbal.current_mode_` is `SET_MODE_RELAX` before turning either axis by hand. In the default dual-yaw `sentry-0` configuration, move the DR16 right switch to its top position.
2. Open the ELF that matches the running firmware in Ozone. Expand the static `gimbal` object under `XRobotMain` in **Watched Data**. Keep the program running and enable live updates. Read angular velocities during motion and compare angles before and after the turn.
3. Viewed from above, counterclockwise is positive. First turn only the big axis and let the small axis follow without changing its relative angle. Then hold the big axis stationary and turn only the small axis. Check the signs below, then repeat clockwise and verify that every nonzero sign reverses.

### 预期符号 / Expected signs

下表按当前模型的方向约定和电机配置（大轴 `reverse: true`、小轴 `reverse: false`）列出逆时针手转的预期。字段均位于 `gimbal` 下。对角度看变化量，对速度看转动时的读数。

The table shows expected readings for counterclockwise hand rotation under the model's sign convention and the current motor configuration (big axis `reverse: true`, small axis `reverse: false`). All fields are under `gimbal`. Angle entries refer to changes, and rate entries refer to readings during motion.

| Ozone 字段 / Field | 只转大轴 / Big yaw only | 只转小轴 / Small yaw only |
| --- | --- | --- |
| `motor_yaw_big_feedback_.position` | ↓ | Δ ≈ 0 |
| `motor_yaw_big_feedback_.omega` | − | ≈ 0 |
| `test_data_.state_e2` | + | ≈ 0 |
| `abs_angle_yaw_` / `test_data_.state_e1` | Δ ≈ 0 | ↑ |
| `big_yaw_angle_` | ↑ | Δ ≈ 0 |
| `relative_yaw_` | ↓ | ↓ |
| `motor_yaw_small_feedback_.omega` | ≈ 0 | + |
| `yaw_` | ↑ | ↑ |
| `yaw_omega_` / `test_data_.state_e3` | + | + |

大轴的 LQR 速度状态取 `-motor_yaw_big_feedback_.omega`。小轴编码器测相对大轴的运动，末端 IMU 测末端运动。`RELAX` 下目标 yaw 速度为零，因此 `state_e3` 与 `yaw_omega_` 一致。角度跨越回绕边界时，用转动中的速度符号判断方向。

The LQR big-axis rate is `-motor_yaw_big_feedback_.omega`. The small-axis encoder measures motion relative to the big axis, and the IMU measures end-effector motion. The target yaw rate is zero in `RELAX`, so `state_e3` equals `yaw_omega_`. Use the rate sign during motion if an angle wraps.

这项手转测试用于验证编码器和 IMU 的反馈方向。处于 `RELAX` 时，`lqr_tau_big` 和 `lqr_tau_small` 仍会更新为诊断值。采用 B2 的固件在此模式下 `test_data_.yaw_accel_ff` 应为零，实际出力方向需单独验证。

This hand-rotation test verifies encoder and IMU feedback directions. In `RELAX`, `lqr_tau_big` and `lqr_tau_small` still update for diagnostics. With B2 firmware, `test_data_.yaw_accel_ff` should be zero in this mode. Motor torque direction requires a separate check.
