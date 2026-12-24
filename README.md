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
          pit_theta: -0.1
          j_pit: 0.014
          patrol_range: 455.0
          patrol_omega: 0.01
          reverse_flag: true
          gyro_topic_name: "gimbal_gyro"
```

## 接口变更 / Migration

- `motor_yaw` 改名为 `motor_yaw_small`；`motor_yaw_big` 改为必填引用，不再使用指针。两个 Yaw 电机均直接传入实例名。
- 旧配置需补齐上例的 Pitch 参数和陀螺仪 Topic。Pitch 角速度使用取反后的陀螺仪 Y 轴，Yaw LQR 的第四项状态使用陀螺仪 Z 轴。
- 模式事件仍然是 `DoubleyawEvent`。`GetTestData()` 保留 `state_e0` 到 `state_e3` 以及 `lqr_tau_big` 和 `lqr_tau_small`，不再包含 PID 对比值或限幅标志。

Rename `motor_yaw` to `motor_yaw_small` and pass `motor_yaw_big` by reference, not by pointer. Add the pitch parameters and gyro topic shown above. The pitch loop uses the negated gyro Y rate. The yaw LQR uses the gyro Z rate as its fourth state. The event type remains `DoubleyawEvent`. `GetTestData()` now reports the four state values and both LQR torque requests, without PID comparison values or clamp flags.

## 运行行为 / Runtime behavior

- `RELAX` 仍更新诊断数据，但不发送力矩。`ZERO` 使用 `small_yaw_zero` 作为末端目标角，并放松 Pitch。
- Pitch 角度目标受电机角度限位约束，力矩由串级 PID、惯量前馈和重力补偿共同计算。小 Yaw、大 Yaw 和 Pitch 电机相对各自零点的角度（rad）分别发布到 `yawmotor_angle`、`big_yawmotor_angle` 和 `pitchmotor_angle`。

`RELAX` keeps diagnostics available without sending torque. `ZERO` sets the yaw target to `small_yaw_zero` and relaxes pitch. Pitch clamps its angle target to the motor travel limits and computes torque from cascaded PID, inertia feedforward, and gravity compensation. The module publishes small-yaw, big-yaw, and pitch motor angles relative to their configured zeros in radians on `yawmotor_angle`, `big_yawmotor_angle`, and `pitchmotor_angle`, respectively.

`tools/` 中的旧版方案与切换说明仅供历史参考，当前接口以 `Doubleyaw.hpp` 为准。The older controller proposals and switch instructions in `tools/` are historical; `Doubleyaw.hpp` defines the current interface.
