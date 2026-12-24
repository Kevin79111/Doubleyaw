# 双Yaw云台控制符号约定文档
# Double Yaw Gimbal Control Sign Convention

**目的**：确保从PID切换到LQR控制时力矩输出方向保持一致，避免符号错误导致系统不稳定。

## 1. 物理坐标系定义

```
底座 (Base)
   ↓ 大轴电机 (motor_yaw_big_)
大轴 (Big Yaw)
   ↓ 小轴电机 (motor_yaw_)
末端 (Endpoint / Small Yaw)
```

## 2. 核心变量及其符号约定

### 2.1 传感器反馈（来自IMU）

| 变量 | 物理意义 | 正方向 | 来源 |
|------|---------|--------|------|
| `euler_.Yaw()` | 末端绝对yaw角 (rad) | 逆时针（俯视） | IMU姿态解算 |
| `EULER.Pitch()` | 末端绝对pitch角 (rad) | 低头为正 | IMU姿态解算 |
| `gyro_data_.z()` | 末端yaw轴角速度 (rad/s) | 逆时针（俯视） | IMU陀螺仪 |
| `GYRO.y()` | 末端pitch轴角速度 (rad/s) | 低头为正 | IMU陀螺仪 |

Pitch 控制环直接使用 FLU 反馈和命令，抬头为负。`reverse_flag` 指定电机正向是否与 FLU Pitch 同向，用于换算编码器限位和总力矩。

### 2.2 电机反馈

| 变量 | 物理意义 | 符号约定 | 代码位置 |
|------|---------|---------|---------|
| `motor_yaw_feedback_.abs_angle` | 小轴电机绝对角度 (rad) | 电机编码器原始值 | Line 326 |
| `motor_yaw_feedback_.omega` | 小轴电机角速度 (rad/s) | ⚠️ **方向待确认** | Line 326 |
| `motor_yaw_big_feedback_.omega` | 大轴电机角速度 (rad/s) | 相对底座，逆时针为正 | Line 331 |

**关键问题**：`motor_yaw_feedback_.omega` 是相对大轴的角速度还是绝对角速度？

### 2.3 计算得到的变量

| 变量 | 计算公式 | 物理意义 | 代码位置 |
|------|---------|---------|---------|
| `abs_angle_yaw_` | `motor_yaw_feedback_.abs_angle - yaw_zero_` | 小轴相对零点的角度 | Line 339 |
| `current_yaw_` | `yaw_zero_ - motor_yaw_feedback_.abs_angle` | ⚠️ **注意取反**: `-abs_angle_yaw_` | Line 340 |

## 3. Yaw小轴控制器符号约定（当前PID实现）

### 3.1 控制流程（Solve函数，Line 630-636）

```cpp
// 1. 误差定义（正标准）
float yaw_error = target_yaw_angle - euler_.Yaw();
//    yaw_error > 0 表示：目标角度大于当前角度，需要正向旋转

// 2. 角度环PID（误差 → 目标角速度）
float target_yaw_omega = pid_yaw_angle_.Calculate(yaw_error, 0.0f, dt_);
//    输出：K * yaw_error
//    yaw_error > 0 → target_yaw_omega > 0

// 3. 惯量前馈（加速度 → 力矩）
float ff_yaw = JFeedforward(target_yaw_omega, last_yaw_omega_, dt_, j_yaw_) 
             + j_yaw_ * target_yaw_ddot_;
//    ff_yaw = J * Δω/Δt + J * ω̈
//    需要加速 → 输出正力矩

// 4. 速度环PID（角速度误差 → 力矩修正）
float fb_yaw = pid_yaw_omega_.Calculate(target_yaw_omega, gyro_data_.z(), dt_);
//    输出：K * (target_yaw_omega - gyro_data_.z())
//    实际角速度小于目标 → 输出正力矩

// 5. 阻尼项（⚠️ 符号待验证）
float damping = motor_yaw_feedback_.omega * this->yaw_k_;
//    ⚠️ 阻尼应该是负反馈，但这里直接相加
//    推测：yaw_k_ < 0（配置为负值），或 motor_yaw_feedback_.omega 符号特殊

// 6. 总输出
yaw_output = ff_yaw + fb_yaw + damping;
```

### 3.2 力矩输出方向

```cpp
auto yaw_motor_cmd = Motor::MotorCmd({
    .mode = Motor::ControlMode::MODE_TORQUE, 
    .torque = out_yaw  // ← 直接作为力矩输出
});
motor_control(motor_yaw_, motor_yaw_feedback_, yaw_motor_cmd);
```

**输出符号约定**：
- **`out_yaw > 0`**：小轴电机输出正向力矩
- **正向力矩的物理方向**：使末端逆时针旋转（俯视）

## 4. Yaw大轴控制器符号约定（当前PID实现）

### 4.1 控制流程（Control函数，Line 476-481）

```cpp
// 1. 位置环（回中控制）
//    目标：让 current_yaw_ → 0，即让小轴回到零点
target_big_omega_ = -pid_follow_.Calculate(0.0f, current_yaw_, dt_);
//    PID输出 = K * (0 - current_yaw_) = -K * current_yaw_
//    由于 current_yaw_ = -abs_angle_yaw_
//    PID输出 = -K * (-abs_angle_yaw_) = K * abs_angle_yaw_
//    
//    再取负号：target_big_omega_ = -K * abs_angle_yaw_
//    
//    物理意义：如果小轴偏正向(abs_angle_yaw_ > 0)，
//             大轴目标角速度为负（反向追赶）

// 2. 速度环
float out_yaw_big = pid_yaw_big_omega_.Calculate(
    target_big_omega_, motor_yaw_big_feedback_.omega, dt_);
//    输出：K * (target_big_omega_ - motor_yaw_big_feedback_.omega)
```

### 4.2 力矩输出方向

```cpp
auto yaw_big_motor_cmd = Motor::MotorCmd({
    .mode = Motor::ControlMode::MODE_TORQUE,
    .torque = out_yaw_big  // ← 直接作为力矩输出
});
motor_control(motor_yaw_big_, motor_yaw_big_feedback_, yaw_big_motor_cmd);
```

**输出符号约定**：
- **`out_yaw_big > 0`**：大轴电机输出正向力矩
- **正向力矩的物理方向**：使大轴逆时针旋转（俯视）

## 5. LQR实现时必须保持的约定

### 5.1 状态向量定义（与PID保持一致）

```cpp
E = [e_psi,     // 末端角误差 = target_yaw_angle - euler_.Yaw()
     e_qs,      // 小轴回中误差 = -(motor_yaw_feedback_.abs_angle - yaw_zero_)
                //              = -abs_angle_yaw_ = current_yaw_
     qb_dot,    // 大轴角速度 = motor_yaw_big_feedback_.omega
     qs_dot]    // 小轴相对角速度（待确认具体反馈源）
```

### 5.2 控制律

```cpp
// LQR控制律：u = -K * E
float tau_big   = -(K[0][0]*E[0] + K[0][1]*E[1] + K[0][2]*E[2] + K[0][3]*E[3]);
float tau_small = -(K[1][0]*E[0] + K[1][1]*E[1] + K[1][2]*E[2] + K[1][3]*E[3]);
```

### 5.3 力矩输出（保持与PID相同的方向）

```cpp
// 小轴输出
auto yaw_motor_cmd = Motor::MotorCmd({
    .mode = Motor::ControlMode::MODE_TORQUE,
    .torque = tau_small  // 正值 → 末端逆时针旋转
});

// 大轴输出
auto yaw_big_motor_cmd = Motor::MotorCmd({
    .mode = Motor::ControlMode::MODE_TORQUE,
    .torque = tau_big    // 正值 → 大轴逆时针旋转
});
```

## 6. 关键检查点（切换到LQR前必须验证）

### ✅ 检查列表

- [ ] **状态误差定义**：确认 `e_psi` 和 `e_qs` 的符号
  - `e_psi = target - actual`（正标准）
  - `e_qs` 的定义需要与大轴回中逻辑一致

- [ ] **角速度反馈源**：
  - `qb_dot` 使用 `motor_yaw_big_feedback_.omega`
  - `qs_dot` 需要确认：是相对角速度还是绝对角速度？

- [ ] **增益矩阵符号**：MATLAB计算的K矩阵是否考虑了控制律中的负号？
  - MATLAB中：`u = -K * x`
  - C++实现必须保持相同约定

- [ ] **力矩方向测试**：
  - 给定正误差 → 应输出正向修正力矩
  - 可通过小幅度阶跃测试验证符号正确性

- [ ] **阻尼项处理**：
  - PID中的 `motor_yaw_feedback_.omega * yaw_k_` 在LQR中已包含在状态反馈中
  - 不要重复添加

## 7. 待确认的问题（需要查看实际配置文件）

### 7.1 参数数值

需要检查配置文件（`User/RobotConfig/*.yaml`）中的实际参数值：

```yaml
# 需要确认的参数
yaw_k: ???        # 如果为负值，说明阻尼项符号已修正
j_yaw: ???        # 应对应 J_s（小轴惯量）还是 J_s+J_b？
```

### 7.2 电机反馈方向

需要通过实验或查看电机配置确认：
- `motor_yaw_feedback_.omega` 的物理方向
- 是否与IMU的 `gyro_data_.z()` 在同一坐标系下

## 8. 推荐的验证流程

### 8.1 符号验证实验

1. **静态测试**：云台静止，手动偏转小轴
   - 记录 `abs_angle_yaw_` 和 `current_yaw_` 的符号
   - 验证与定义一致

2. **开环测试**：给定小幅度恒定力矩
   - 记录电机角速度反馈的符号
   - 验证力矩-角速度方向一致

3. **闭环测试**：LQR上线前
   - 先用很小的增益（K矩阵×0.1）
   - 观察误差减小方向
   - 如果误差放大 → 符号错误，立即停止

### 8.2 切换策略

```cpp
// 建议的控制器切换逻辑
#define USE_LQR_CONTROL 0  // 0=PID, 1=LQR

#if USE_LQR_CONTROL
    SolveYawLqr(out_yaw_big, out_yaw);
#else
    // 原PID控制
    Solve(out_pit, out_yaw, target_pit_cmd_, target_yaw_cmd_, dt_);
    target_big_omega_ = -pid_follow_.Calculate(0.0f, current_yaw_, dt_);
    out_yaw_big = pid_yaw_big_omega_.Calculate(...);
#endif
```

## 9. 总结

### 核心约定（必须保持）

1. **误差 = 目标 - 实际**（正标准定义）
2. **正力矩 → 逆时针旋转**（俯视）
3. **LQR控制律**：`u = -K * E`（负反馈）
4. **力矩输出直接使用**：`MODE_TORQUE` 模式无需额外转换

### 危险信号（如果出现，立即检查符号）

- ⚠️ 云台开始振荡且振幅增大 → 可能正反馈
- ⚠️ 给定正误差但系统反向运动 → 符号错误
- ⚠️ 角速度反馈与期望方向相反 → 传感器符号错误

---

**文档版本**：v1.0  
**创建日期**：生成于LQR设计前  
**维护者**：在实现LQR后更新实测验证结果
