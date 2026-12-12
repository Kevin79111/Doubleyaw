# Doubleyaw · LQR

本分支只支持双 Yaw，大小轴必须同时提供。控制器只计算 LQR，不再计算对照 PID，也不提供单轴回退。

This branch requires both yaw motors. It runs only the dual-yaw LQR controller, without a parallel PID calculation or a single-axis fallback.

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
          yaw_zero: 2.62
          thread_priority: LibXR::Thread::Priority::HIGH
          euler_topic_name: "gimbal_euler"
          gimbal_cmd_topic_name: "gimbal_cmd"
```

## 接口变更 / Migration

- `motor_yaw` 改名为 `motor_yaw_small`；`motor_yaw_big` 改为必填引用，不再使用指针。两个 Yaw 电机均直接传入实例名。
- 不再传 `referee`、PID 参数、前馈参数或 `gyro_topic_name`。`Param` 的全部六个字段见上例。
- 模式事件仍然是 `DoubleyawEvent`。`GetTestData()` 保留 `state_e0` 到 `state_e3` 以及 `lqr_tau_big` 和 `lqr_tau_small`，不再包含 PID 对比值或限幅标志。

Rename `motor_yaw` to `motor_yaw_small` and pass `motor_yaw_big` by reference, not by pointer. Remove `referee` and use only the six `Param` fields shown above. The event type remains `DoubleyawEvent`. `GetTestData()` now reports the four state values and both LQR torque requests, without PID comparison values or clamp flags.

## 运行行为 / Runtime behavior

- `RELAX` 仍更新诊断数据，但不发送力矩。`ZERO` 使用 `yaw_zero` 作为末端目标角，并放松 Pitch。
- Pitch 不运行闭环；普通模式下请求零力矩。`yawmotor_angle` 和 `pitchmotor_angle` 仍发布相对各自零点的角度（rad）。

`RELAX` keeps diagnostics available without sending torque. `ZERO` sets the yaw target to `yaw_zero` and relaxes pitch. Pitch has no closed loop and requests zero torque in normal operation. The module publishes `yawmotor_angle` and `pitchmotor_angle` relative to the configured zeros in radians.

`tools/` 中的旧版方案与切换说明仅供历史参考，当前接口以 `Doubleyaw.hpp` 为准。The older controller proposals and switch instructions in `tools/` are historical; `Doubleyaw.hpp` defines the current interface.
