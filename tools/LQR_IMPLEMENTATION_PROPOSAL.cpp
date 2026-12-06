/*
 * 双Yaw云台LQR控制器代码改动方案
 * 最小改动实现 - 代码示例
 *
 * 改动点：
 * 1. 添加 YAW_LQR_K 增益矩阵常量
 * 2. 添加 SolveYawLqr() 成员函数
 * 3. 修改 Control() 函数中的大轴控制逻辑
 * 4. 添加编译开关控制PID/LQR切换
 */

// ============================================================================
// 改动1: 在 Doubleyaw.hpp 私有成员区域添加 LQR 增益矩阵和控制开关
// 位置：class Doubleyaw 的 private 区域，建议放在 line 505 附近
// ============================================================================

#define USE_YAW_LQR 1  // 0=PID控制, 1=LQR控制

#if USE_YAW_LQR
  // LQR 增益矩阵 K (2x4)
  // 控制律: [tau_big, tau_small]^T = -K * [e_psi, e_qs, qb_dot, qs_dot]^T
  //
  // 状态向量定义:
  //   e_psi:  末端角误差 = -(target_yaw - euler_.Yaw() + abs_angle_yaw_)
  //   e_qs:   小轴回中误差 = abs_angle_yaw_
  //   qb_dot: 大轴角速度 = motor_yaw_big_feedback_.omega
  //   qs_dot: 小轴相对角速度 = motor_yaw_feedback_.omega
  //
  // 注意: 此矩阵需要通过 MATLAB 脚本 tools/double_yaw_lqr_design.m 计算
  //       当前使用占位值，实际使用前必须替换为计算结果
  static constexpr float YAW_LQR_K[2][4] = {
      {10.0f, 2.0f, 0.7f, 0.2f},   // tau_big 增益 (占位值)
      {-2.0f, 19.0f, -0.01f, 0.9f} // tau_small 增益 (占位值)
  };

  // 惯量参数 (kg·m²) - 用于验证和前馈补偿
  static constexpr float J_YAW_SMALL = 0.005505765f;
  static constexpr float J_YAW_BIG = 0.026494235f;
#endif

// ============================================================================
// 改动2: 添加 SolveYawLqr 成员函数
// 位置：class Doubleyaw 的 private 区域，建议放在 Solve() 函数后面
// ============================================================================

#if USE_YAW_LQR
  /**
   * @brief 使用LQR计算双yaw轴力矩输出。
   *        Compute double-yaw torque outputs using LQR.
   *
   * @param tau_big 输出：大轴电机力矩 (N·m)。
   *                Output: big yaw motor torque (N·m).
   * @param tau_small 输出：小轴电机力矩 (N·m)。
   *                  Output: small yaw motor torque (N·m).
   * @param target_yaw 目标yaw角 (rad)。
   *                   Target yaw angle (rad).
   *
   * @note 状态反馈控制律: u = -K * E
   *       固定底座、固定目标、小轴期望回中的假设。
   */
  void SolveYawLqr(float& tau_big, float& tau_small,
                   const LibXR::CycleValue<float>& target_yaw) const
  {
    // 1. 计算状态向量 E = [e_psi, e_qs, qb_dot, qs_dot]

    // 末端角误差（target - actual）
    const float YAW_ERROR = LibXR::CycleValue<float>(target_yaw) - euler_.Yaw();

    // 小轴相对角（小轴偏离零点的角度）
    const float THETA_SMALL = abs_angle_yaw_;

    // 状态向量构建（与旧LQR代码保持一致）
    const float E[4] = {
        -YAW_ERROR - THETA_SMALL,         // E[0]: 末端角误差（特殊定义）
        THETA_SMALL,                      // E[1]: 小轴回中误差
        motor_yaw_big_feedback_.omega,    // E[2]: 大轴角速度
        motor_yaw_feedback_.omega         // E[3]: 小轴相对角速度
    };

    // 2. 状态反馈控制律: u = -K * E
    tau_big = 0.0f;
    tau_small = 0.0f;

    for (unsigned i = 0; i < 4; ++i)
    {
      tau_big -= YAW_LQR_K[0][i] * E[i];
      tau_small -= YAW_LQR_K[1][i] * E[i];
    }

    // 3. 力矩限幅（可选，根据电机规格）
    // constexpr float MAX_TORQUE = 1.0f;  // N·m
    // tau_big = std::clamp(tau_big, -MAX_TORQUE, MAX_TORQUE);
    // tau_small = std::clamp(tau_small, -MAX_TORQUE, MAX_TORQUE);
  }
#endif

// ============================================================================
// 改动3: 修改 Control() 函数中的双yaw控制逻辑
// 位置：Control() 函数内，line 439-490 附近
// ============================================================================

/*
原代码（line 439-490）:

    PitchLimit(target_pit_cmd_, euler_.Pitch(), motor_pit_feedback_.abs_angle,
               pit_max_angle_, pit_min_angle_, reverse_flag_);
    Solve(out_pit, out_yaw, target_pit_cmd_, target_yaw_cmd_, dt_);

    auto yaw_motor_cmd =
        Motor::MotorCmd({.mode = Motor::ControlMode::MODE_TORQUE, .torque = out_yaw});
    auto pit_motor_cmd =
        Motor::MotorCmd({.mode = Motor::ControlMode::MODE_TORQUE, .torque = out_pit});

    // ... motor_control lambda ...

    if (current_mode_ == DoubleyawEvent::SET_MODE_ZERO)
    {
      motor_pit_->Relax();
    }
    else
    {
      motor_control(motor_pit_, motor_pit_feedback_, pit_motor_cmd);
    }
    motor_control(motor_yaw_, motor_yaw_feedback_, yaw_motor_cmd);
    if (motor_yaw_big_ != nullptr)
    {
      target_big_omega_ = -pid_follow_.Calculate(0.0f, current_yaw_, dt_);
      float out_yaw_big = pid_yaw_big_omega_.Calculate(
          target_big_omega_, motor_yaw_big_feedback_.omega, dt_);
      auto yaw_big_motor_cmd = Motor::MotorCmd(
          {.mode = Motor::ControlMode::MODE_TORQUE, .torque = out_yaw_big});
      motor_control(motor_yaw_big_, motor_yaw_big_feedback_, yaw_big_motor_cmd);
    }

修改为（保持原有结构，仅替换双yaw部分）:
*/

void Control()  // 这是修改后的完整 Control() 函数示例
{
  this->torque_ = -this->pit_lc_ * sinf(euler_.Pitch() + this->pit_theta_);
  float out_pit = 0.0f;
  float out_yaw = 0.0f;
  float out_yaw_big = 0.0f;

  if (current_mode_ == DoubleyawEvent::SET_MODE_RELAX)
  {
    motor_yaw_->Disable();
    motor_pit_->Disable();
    if (motor_yaw_big_ != nullptr)
    {
      motor_yaw_big_->Disable();
    }
    return;
  }

  // Pitch控制（保持不变）
  PitchLimit(target_pit_cmd_, euler_.Pitch(), motor_pit_feedback_.abs_angle,
             pit_max_angle_, pit_min_angle_, reverse_flag_);
  Solve(out_pit, out_yaw, target_pit_cmd_, target_yaw_cmd_, dt_);

  // ========== 双Yaw控制：PID vs LQR 切换 ==========
#if USE_YAW_LQR
  // LQR控制模式
  if (motor_yaw_big_ != nullptr)
  {
    // 使用LQR计算双轴力矩
    SolveYawLqr(out_yaw_big, out_yaw, target_yaw_cmd_);
  }
  else
  {
    // 单轴模式：降级为PID（保留原逻辑）
    // out_yaw 已由 Solve() 计算
  }
#else
  // PID控制模式（原有代码）
  // out_yaw 已由 Solve() 计算
  if (motor_yaw_big_ != nullptr)
  {
    target_big_omega_ = -pid_follow_.Calculate(0.0f, current_yaw_, dt_);
    out_yaw_big = pid_yaw_big_omega_.Calculate(
        target_big_omega_, motor_yaw_big_feedback_.omega, dt_);
  }
#endif

  // ========== 力矩输出（保持不变）==========
  auto yaw_motor_cmd =
      Motor::MotorCmd({.mode = Motor::ControlMode::MODE_TORQUE, .torque = out_yaw});
  auto pit_motor_cmd =
      Motor::MotorCmd({.mode = Motor::ControlMode::MODE_TORQUE, .torque = out_pit});

  auto motor_control =
      [&](Motor* motor, const Motor::Feedback& fb, const Motor::MotorCmd& cmd)
  {
    if (fb.state == 0)
    {
      motor->Enable();
    }
    else if (fb.state != 0 and fb.state != 1)
    {
      motor->ClearError();
    }
    else
    {
      motor->Control(cmd);
    }
  };

  // Pitch输出
  if (current_mode_ == DoubleyawEvent::SET_MODE_ZERO)
  {
    motor_pit_->Relax();
  }
  else
  {
    motor_control(motor_pit_, motor_pit_feedback_, pit_motor_cmd);
  }

  // 小轴Yaw输出
  motor_control(motor_yaw_, motor_yaw_feedback_, yaw_motor_cmd);

  // 大轴Yaw输出
  if (motor_yaw_big_ != nullptr)
  {
    auto yaw_big_motor_cmd = Motor::MotorCmd(
        {.mode = Motor::ControlMode::MODE_TORQUE, .torque = out_yaw_big});
    motor_control(motor_yaw_big_, motor_yaw_big_feedback_, yaw_big_motor_cmd);
  }
}

// ============================================================================
// 使用说明
// ============================================================================

/*
1. 编译前准备:
   - 运行 MATLAB 脚本: tools/double_yaw_lqr_design.m
   - 将生成的 YAW_LQR_K 矩阵替换上面的占位值
   - 确认惯量参数 J_YAW_SMALL 和 J_YAW_BIG 正确

2. 编译开关:
   - 设置 USE_YAW_LQR = 1 启用LQR控制
   - 设置 USE_YAW_LQR = 0 恢复PID控制（零风险回退）

3. 测试流程:
   a. 小增益测试: 将计算的 K 矩阵所有元素 × 0.1
   b. 观察云台响应，确认误差收敛（不发散）
   c. 逐步增大增益至设计值

4. 符号验证:
   - 给定正yaw误差，云台应正向旋转
   - 小轴偏离零点时，大轴应反向追赶
   - 参考文档: tools/SIGN_CONVENTION.md

5. 安全措施:
   - 建议启用力矩限幅（取消注释 std::clamp）
   - 准备紧急停止按钮（SET_MODE_RELAX）
   - 首次测试时降低运动范围

6. 性能调优:
   - 如果响应过快/振荡: 增大 R 权重（减小增益）
   - 如果跟踪慢/稳态误差大: 增大 Q 权重（增大增益）
   - 修改权重后重新运行 MATLAB 脚本
*/

// ============================================================================
// 调试建议（可选添加）
// ============================================================================

#if USE_YAW_LQR && defined(DEBUG_LQR)
  // 在 private 区域添加调试变量
  volatile float debug_e_psi_ = 0.0f;
  volatile float debug_e_qs_ = 0.0f;
  volatile float debug_qb_dot_ = 0.0f;
  volatile float debug_qs_dot_ = 0.0f;
  volatile float debug_tau_big_ = 0.0f;
  volatile float debug_tau_small_ = 0.0f;

  // 在 SolveYawLqr() 中添加（计算后）：
  /*
  debug_e_psi_ = E[0];
  debug_e_qs_ = E[1];
  debug_qb_dot_ = E[2];
  debug_qs_dot_ = E[3];
  debug_tau_big_ = tau_big;
  debug_tau_small_ = tau_small;
  */
#endif
