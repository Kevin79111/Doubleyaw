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
- Pitch 角度目标受电机角度限位约束，力矩由串级 PID、惯量前馈和重力补偿共同计算。小 Yaw、大 Yaw 和 Pitch 电机相对各自零点的角度（rad）分别发布到 `yawmotor_angle`、`big_yawmotor_angle` 和 `pitchmotor_angle`。

`DoubleyawEvent` supports `RELAX`, `COMMON`, `AUTOPATROL` and `LOW_SENSITIVITY`. Task callbacks request mode changes. The gimbal thread applies them, resets the PID loops and controls the motors. `RELAX` disables all three motors for at least one control cycle and keeps diagnostics available. The yaw LQR uses `small_yaw_zero` as the small joint's mechanical center.

In automatic control, `AUTOPATROL` starts a triangular sweep at the measured pitch whenever tracking is lost. `patrol_range` is the amplitude in mrad and `patrol_omega` is the angular frequency in rad/ms. The example sweeps ±0.455 rad with a period of about 0.628 s. Pitch clamps its target to the motor travel limits and computes torque from cascaded PID, inertia feedforward and gravity compensation. The module publishes small-yaw, big-yaw and pitch motor angles relative to their configured zeros in radians on `yawmotor_angle`, `big_yawmotor_angle` and `pitchmotor_angle`, respectively.

`tools/` 中的旧版方案与切换说明仅供历史参考，当前接口以 `Doubleyaw.hpp` 为准。The older controller proposals and switch instructions in `tools/` are historical; `Doubleyaw.hpp` defines the current interface.
