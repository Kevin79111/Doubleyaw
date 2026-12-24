# Doubleyaw · LQR

大、小 Yaw 使用 LQR 联合控制，Pitch 使用串级 PID。启用 Yaw 控制需要接入两台 Yaw 电机。

The LQR controller drives both yaw motors together. Yaw control requires both motors. Pitch uses cascaded PID.

## XRobot 1.0

在模块清单中使用 `Kevin79111/Doubleyaw@LQR`。在此模块之前定义 `cmd`、`ref` 和三个电机实例。以下参数取自默认产品配置。

Request `Kevin79111/Doubleyaw@LQR`. Define `cmd`, `ref` and the three motors before this module. The example uses the default product's parameters.

```yaml
modules:
  - module: Kevin79111/Doubleyaw
    id: gimbal
    args:
      - cmd: cmd
      - motor_pit: motor_pit
      - motor_yaw: motor_yaw
      - referee: '&ref'
      - motor_yaw_big: '&motor_yaw_big'
      - param:
          task_stack_depth: 1536
          pid_pit_angle: '{.k = 1.0, .p = 20.0, .i = 0.0, .d = 0.03, .i_limit = 0.0, .out_limit = 0.0, .cycle = true}'
          pid_pit_omega: '{.k = 1.0, .p = 0.3, .i = 0.0, .d = 0.0, .i_limit = 0.0, .out_limit = 0.0, .cycle = false}'
          pit_max_angle: 1.8
          pit_min_angle: 0.3
          pit_lc: 0.6
          pit_theta: -0.1
          j_pit: 0.014
          pit_zero: 0.8
          yaw_zero: 1.8
          patrol_range: 455.0
          patrol_omega: 0.01
          reverse_flag: true
          thread_priority: LibXR::Thread::Priority::HIGH
          euler_topic_name: "gimbal_euler"
          gyro_topic_name: "gimbal_gyro"
          gimbal_cmd_topic_name: "gimbal_cmd"
```

## 接口变更 / Migration

- 从旧版 LQR 配置迁移时，将 `motor_yaw_small` 改为 `motor_yaw`，添加 `referee`，并按上例调整 `param` 字段顺序。`referee` 可传 `&ref` 或 `nullptr`。大轴传入 `&motor_yaw_big`，缺少大轴时控制器会禁用小轴。
- 从 Gimbal 迁移时，模块名改为 `Kevin79111/Doubleyaw`，事件绑定改用 `DoubleyawEvent`。命令类型为 `CMD::GimbalCMD`，默认命令 Topic 为 `gimbal_cmd`。

For earlier LQR configurations, rename `motor_yaw_small` to `motor_yaw`, add `referee` (`&ref` or `nullptr`) and follow the field order above. Pass `&motor_yaw_big` for the outer motor. Omitting it disables the small yaw motor. For Gimbal configurations, use `Kevin79111/Doubleyaw` and bind events with `DoubleyawEvent`.

## 运行行为 / Runtime behavior

- 自动控制且 AI 目标有效时，`GetTestData().state_e3` 为末端角速度误差 `gyro_data_.z() - target_yaw_dot_`（rad/s）。`state_e2` 为大轴反馈 `-motor_yaw_big_feedback_.omega`。手动、`RELAX`、`ZERO`、AI 目标无效或 `yaw_dot` 非有限值时，末端目标角速度置零。
- `RELAX` 仍更新诊断数据，但不发送力矩。`ZERO` 使用 `yaw_zero` 作为末端目标角，并放松 Pitch。
- Pitch 角度目标受电机角度限位约束，力矩由串级 PID、惯量前馈和重力补偿共同计算。`yawmotor_angle` 和 `pitchmotor_angle` 仍发布相对各自零点的角度（rad）。

In automatic tracking, `state_e3` is the gyro Z rate minus the host's target yaw rate in rad/s. `state_e2` is the sign-corrected big motor speed. The target rate defaults to zero in manual control, `RELAX`, `ZERO`, or when the AI target or rate is invalid.

`RELAX` keeps diagnostics available without sending torque. `ZERO` sets the yaw target to `yaw_zero` and relaxes pitch. Pitch clamps its angle target to the motor travel limits and computes torque from cascaded PID, inertia feedforward, and gravity compensation. The module publishes `yawmotor_angle` and `pitchmotor_angle` relative to the configured zeros in radians.

`tools/` 中的旧版方案与切换说明仅供历史参考，当前接口以 `Doubleyaw.hpp` 为准。The older controller proposals and switch instructions in `tools/` are historical; `Doubleyaw.hpp` defines the current interface.
