#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 云台控制模块：pitch 串级 PID 与双 yaw LQR / Doubleyaw control Module with cascaded pitch PID and dual-yaw LQR
depends:
- id: QDU-Robomaster/CMD
  ref: same-or-dev
- id: QDU-Robomaster/Motor
  ref: same-or-dev
- id: QDU-Robomaster/Referee
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <cmath>
#include <cstdlib>
#include <cstring>

#include "CMD.hpp"
#include "Motor.hpp"
#include "Referee.hpp"
#include "cycle_value.hpp"
#include "event.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

#define UI_GIMBAL_LAYER 3

/// 云台最大角速度输入 (rad/s)
/// Maximum angular-velocity input of the gimbal (rad/s)
static constexpr float GIMBAL_MAX_SPEED = static_cast<float>(LibXR::TWO_PI) * 2.0f;

/**
 * @brief 云台模式事件。
 *        Doubleyaw mode events.
 */
enum class DoubleyawEvent : uint8_t
{
  SET_MODE_RELAX,            ///< 放松：失能电机，目标清零
                             ///< Relax: motors disabled, targets cleared
  SET_MODE_COMMON,           ///< 常规控制
                             ///< Normal control
  SET_MODE_AUTOPATROL,       ///< 自动巡逻
                             ///< Automatic patrol
  SET_MODE_LOW_SENSITIVITY,  ///< 低灵敏度：操作员输入乘以 0.1
                             ///< Low sensitivity: operator input scaled by 0.1
  SET_MODE_ZERO              ///< Hold yaw at the configured zero; relax pitch.
};

/**
 * @brief 云台控制模块：pitch 串级 PID 与双 yaw LQR。
 *        Doubleyaw control Module with cascaded pitch PID and dual-yaw LQR.
 */
class Doubleyaw
{
 public:
  struct TestData
  {
    float lqr_tau_big = 0.0f;    ///< 大 yaw 请求力矩 (N·m)
    float lqr_tau_small = 0.0f;  ///< 小 yaw 请求力矩 (N·m)
    float state_e0 = 0.0f;       ///< 末端角误差 (rad)
    float state_e1 = 0.0f;       ///< 小轴回中误差 (rad)
    float state_e2 = 0.0f;       ///< 大轴角速度 (rad/s)
    float state_e3 = 0.0f;       ///< 末端 yaw 角速度误差 (rad/s)
  };

  /**
   * @brief 云台配置参数。
   *        Doubleyaw configuration parameters.
   */
  struct Param
  {
    uint32_t task_stack_depth;  ///< 线程栈深
    ///< Thread stack depth
    LibXR::PID<float>::Param pid_pit_angle;  ///< pitch 角度环 PID
    ///< Pitch angle-loop PID
    LibXR::PID<float>::Param pid_pit_omega;  ///< pitch 角速度环 PID
    ///< Pitch angular-velocity-loop PID
    float pit_max_angle;  ///< pitch 电机角度上限 (rad)，上下限均为 0 时不限位
    ///< Pitch motor angle upper limit (rad); limiting is disabled when both limits are 0
    float pit_min_angle;  ///< pitch 电机角度下限 (rad)
    ///< Pitch motor angle lower limit (rad)
    float pit_lc;  ///< pitch 质心距离 (m，水平向上为正) 乘以质心重力 (N)
    ///< Pitch center-of-mass distance (m, positive upward from the horizontal) times its
    ///< weight (N)
    float pit_theta;  ///< pitch 质心与重力轴线夹角 (rad)
    ///< Angle between the pitch center of mass and the gravity axis (rad)
    float j_pit;  ///< pitch 转动惯量 (kg·m^2)
    ///< Pitch moment of inertia (kg·m^2)
    float pit_zero;  ///< pitch 电机零点 (rad)
    ///< Pitch motor zero point (rad)
    float yaw_zero;  ///< yaw 电机零点 (rad)
    ///< Yaw motor zero point (rad)
    float patrol_range;  ///< 自动巡逻的 pitch 摆动幅度
    ///< Pitch oscillation amplitude of the automatic patrol
    float patrol_omega;  ///< 自动巡逻的角频率，时间以 ms 计 (rad/ms)
    ///< Angular frequency of the automatic patrol, time in ms (rad/ms)
    bool reverse_flag;  ///< pitch 电机角与欧拉角同向为 true
    ///< True when the pitch motor angle and the Euler angle have the same direction
    LibXR::Thread::Priority thread_priority;  ///< 线程优先级
    ///< Thread priority
    const char* euler_topic_name;  ///< 订阅的云台姿态欧拉角 Topic 名称
    ///< Name of the subscribed gimbal Euler angle Topic
    const char* gyro_topic_name;  ///< 订阅的云台角速度 Topic 名称
    ///< Name of the subscribed gimbal angular velocity Topic
    const char* gimbal_cmd_topic_name;  ///< 订阅的云台控制命令 Topic 名称
    ///< Name of the subscribed gimbal command Topic
  };

  /**
   * @brief 构造 Doubleyaw，创建控制线程并注册模式事件。
   *        Construct Doubleyaw, create the control thread and register the mode events.
   *
   * @param cmd 命令模块实例。
   *            Command Module instance.
   * @param motor_pit pitch 轴电机。
   *                  Pitch axis motor.
   * @param motor_yaw yaw 轴电机。
   *                  Yaw axis motor.
   * @param referee Referee 实例指针。
   *                Pointer to a Referee instance.
   * @param motor_yaw_big 大 yaw 轴电机。
   *                      Outer yaw axis motor.
   * @param param 配置参数。
   *              Configuration parameters.
   */
  Doubleyaw(CMD& cmd, Motor& motor_pit, Motor& motor_yaw, Referee* referee,
            Motor* motor_yaw_big, const Param& param)
      : cmd_(cmd),
        pid_pit_angle_(param.pid_pit_angle),
        pid_pit_omega_(param.pid_pit_omega),
        motor_yaw_(&motor_yaw),
        motor_pit_(&motor_pit),
        motor_yaw_big_(motor_yaw_big),
        pit_max_angle_(param.pit_max_angle),
        pit_min_angle_(param.pit_min_angle),
        pit_lc_(param.pit_lc),
        pit_theta_(param.pit_theta),
        j_pit_(param.j_pit),
        pit_zero_(param.pit_zero),
        yaw_zero_(param.yaw_zero),
        patrol_range_(param.patrol_range),
        patrol_omega_(param.patrol_omega),
        reverse_flag_(param.reverse_flag ? 1.0f : -1.0f),
        euler_topic_name_(param.euler_topic_name),
        gyro_topic_name_(param.gyro_topic_name),
        gimbal_cmd_topic_name_(param.gimbal_cmd_topic_name),
        referee_(referee)
  {
    UNUSED(referee_);

    thread_.Create(this, ThreadFunc, "GimbalThread", param.task_stack_depth,
                   param.thread_priority);
    auto lost_ctrl_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Doubleyaw* gimbal, uint32_t event_id)
        {
          UNUSED(in_isr);
          UNUSED(event_id);
          gimbal->SetMode(DoubleyawEvent::SET_MODE_RELAX);
        },
        this);

    auto start_ctrl_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Doubleyaw* gimbal, uint32_t event_id)
        {
          UNUSED(in_isr);
          UNUSED(event_id);
          gimbal->SetMode(DoubleyawEvent::SET_MODE_RELAX);
        },
        this);

    auto callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Doubleyaw* gimbal, uint32_t event_id)
        {
          UNUSED(in_isr);
          gimbal->SetMode(static_cast<DoubleyawEvent>(event_id));
        },
        this);

    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, lost_ctrl_callback);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, start_ctrl_callback);
    gimbal_event_.Register(static_cast<uint32_t>(DoubleyawEvent::SET_MODE_RELAX),
                           callback);
    gimbal_event_.Register(static_cast<uint32_t>(DoubleyawEvent::SET_MODE_COMMON),
                           callback);
    gimbal_event_.Register(static_cast<uint32_t>(DoubleyawEvent::SET_MODE_AUTOPATROL),
                           callback);
    gimbal_event_.Register(
        static_cast<uint32_t>(DoubleyawEvent::SET_MODE_LOW_SENSITIVITY), callback);
    gimbal_event_.Register(static_cast<uint32_t>(DoubleyawEvent::SET_MODE_ZERO),
                           callback);
  };

  Doubleyaw(CMD& cmd, Motor& motor_pit, Motor& motor_yaw, Referee* referee,
            const Param& param = {.task_stack_depth = 2048,
                                  .pid_pit_angle = {.k = 0.0f,
                                                    .p = 0.0f,
                                                    .i = 0.0f,
                                                    .d = 0.0f,
                                                    .i_limit = 0.0f,
                                                    .out_limit = 0.0f,
                                                    .cycle = false},
                                  .pid_pit_omega = {.k = 0.0f,
                                                    .p = 0.0f,
                                                    .i = 0.0f,
                                                    .d = 0.0f,
                                                    .i_limit = 0.0f,
                                                    .out_limit = 0.0f,
                                                    .cycle = false},
                                  .pit_max_angle = 0.0f,
                                  .pit_min_angle = 0.0f,
                                  .pit_lc = 0.0f,
                                  .pit_theta = 0.0f,
                                  .j_pit = 0.0f,
                                  .pit_zero = 0.0f,
                                  .yaw_zero = 0.0f,
                                  .patrol_range = 0.0f,
                                  .patrol_omega = 0.0f,
                                  .reverse_flag = false,
                                  .thread_priority = LibXR::Thread::Priority::MEDIUM,
                                  .euler_topic_name = "gimbal_euler",
                                  .gyro_topic_name = "gimbal_gyro",
                                  .gimbal_cmd_topic_name = "gimbal_cmd"})
      : Doubleyaw(cmd, motor_pit, motor_yaw, referee, nullptr, param)
  {
  }

  /**
   * @brief 控制线程函数：订阅命令、姿态与角速度，每 2 ms 执行一轮 Update、ParseCMD 与
   * Control。 Control thread function: subscribes to the command, attitude and angular
   *        velocity Topics and runs Update, ParseCMD and Control every 2 ms.
   *
   * @param gimbal Doubleyaw 实例指针。
   *               Pointer to the Doubleyaw instance.
   */
  static void ThreadFunc(Doubleyaw* gimbal)
  {
    LibXR::Topic::ASyncSubscriber<CMD::GimbalCMD> cmd_suber(
        gimbal->gimbal_cmd_topic_name_);
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler_suber(
        gimbal->euler_topic_name_);
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro_suber(
        gimbal->gyro_topic_name_);
    cmd_suber.StartWaiting();
    euler_suber.StartWaiting();
    gyro_suber.StartWaiting();

    gimbal->last_online_time_ = LibXR::Timebase::GetMicroseconds();

    while (true)
    {
      if (cmd_suber.Available())
      {
        gimbal->cmd_data_ = cmd_suber.GetData();
        cmd_suber.StartWaiting();
      }
      if (euler_suber.Available())
      {
        gimbal->euler_ = euler_suber.GetData();
        gimbal->euler_.Pitch() *= -1.0f;
        euler_suber.StartWaiting();
      }
      if (gyro_suber.Available())
      {
        gimbal->gyro_data_ = gyro_suber.GetData();
        gimbal->gyro_data_.y() *= -1.0f;
        gyro_suber.StartWaiting();
      }

      gimbal->Update();
      gimbal->ParseCMD();
      gimbal->Control();
      LibXR::Thread::Sleep(2);
    }
  };

  /**
   * @brief 刷新电机反馈与采样间隔，并发布 yaw、pitch 电机相对零点的角度。
   *        Refresh the motor feedback and the sample interval, and publish the yaw and
   *        pitch motor angles relative to their zero points.
   */
  void Update()
  {
    motor_yaw_->Update();
    motor_pit_->Update();
    motor_yaw_feedback_ = motor_yaw_->GetFeedback();
    motor_pit_feedback_ = motor_pit_->GetFeedback();
    if (motor_yaw_big_ != nullptr)
    {
      motor_yaw_big_->Update();
      motor_yaw_big_feedback_ = motor_yaw_big_->GetFeedback();
    }

    auto now = LibXR::Timebase::GetMicroseconds();
    this->dt_ = (now - this->last_online_time_).ToSecondf();
    this->last_online_time_ = now;

    abs_angle_pit_ = motor_pit_feedback_.abs_angle - pit_zero_;
    abs_angle_yaw_ = motor_yaw_feedback_.abs_angle - yaw_zero_;

    topic_yaw_angle_.Publish(abs_angle_yaw_);
    topic_pit_angle_.Publish(abs_angle_pit_);
  }

  /**
   * @brief 按控制模式更新 yaw、pitch 目标、末端 yaw 目标角速度和 pitch 目标导数。
   *        Update angle targets, the endpoint yaw rate and pitch target derivatives.
   */
  void ParseCMD()
  {
    target_yaw_dot_ = 0.0f;
    if (current_mode_ == DoubleyawEvent::SET_MODE_ZERO)
    {
      target_yaw_cmd_ = yaw_zero_;
      return;
    }
    if (cmd_.GetCtrlMode() == CMD::Mode::CMD_OP_CTRL)
    {
      if (current_mode_ == DoubleyawEvent::SET_MODE_LOW_SENSITIVITY)
      {
        target_yaw_cmd_ += cmd_data_.yaw * this->dt_ * GIMBAL_MAX_SPEED * 0.1f;
        target_pit_cmd_ += cmd_data_.pit * this->dt_ * GIMBAL_MAX_SPEED * 0.1f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
      }
      else
      {
        target_yaw_cmd_ += cmd_data_.yaw * this->dt_ * GIMBAL_MAX_SPEED * 1.0f;
        target_pit_cmd_ += cmd_data_.pit * this->dt_ * GIMBAL_MAX_SPEED * 1.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
      }
    }
    else
    {
      if (cmd_.GetAIGimbalStatus())
      {
        target_yaw_cmd_ = cmd_data_.yaw;
        if (current_mode_ != DoubleyawEvent::SET_MODE_RELAX &&
            std::isfinite(cmd_data_.yaw_dot))
        {
          target_yaw_dot_ = cmd_data_.yaw_dot;
        }
        target_pit_cmd_ = cmd_data_.pit;
        target_pit_dot_ = cmd_data_.pit_dot;
        target_pit_ddot_ = cmd_data_.pit_ddot;
      }
      else
      {
        if (current_mode_ == DoubleyawEvent::SET_MODE_AUTOPATROL)
        {
          target_pit_cmd_ -=
              patrol_range_ * (2 / M_PI) *
              asin(sin(patrol_omega_ *
                       (LibXR::Timebase::GetMilliseconds() - patrol_start_time))) /
              1000.0f;
          target_yaw_cmd_ += 1 * dt_;
        }
        else
        {
          target_yaw_cmd_ -= cmd_data_.yaw * this->dt_ * GIMBAL_MAX_SPEED * 1.0f;
          target_pit_cmd_ += cmd_data_.pit * this->dt_ * GIMBAL_MAX_SPEED * 1.0f;
          target_pit_dot_ = 0.0f;
          target_pit_ddot_ = 0.0f;
        }
      }
    }
  }

  /**
   * @brief 下发 pitch PID 与双 yaw LQR 力矩，RELAX 模式下失能电机。
   *        Send pitch PID and dual-yaw LQR torque, and disable motors in RELAX mode.
   */
  void Control()
  {
    float out_yaw = 0.0f;
    float out_yaw_big = 0.0f;
    if (motor_yaw_big_ != nullptr)
    {
      SolveYawLqr(out_yaw_big, out_yaw, target_yaw_cmd_);
    }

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

    if (current_mode_ == DoubleyawEvent::SET_MODE_ZERO)
    {
      motor_pit_->Relax();
    }
    else
    {
      PitchLimit(target_pit_cmd_, euler_.Pitch(), motor_pit_feedback_.abs_angle,
                 pit_max_angle_, pit_min_angle_, reverse_flag_);
      const auto PIT_MOTOR_CMD = Motor::MotorCmd(
          {.mode = Motor::ControlMode::MODE_TORQUE, .torque = SolvePitch()});
      motor_control(motor_pit_, motor_pit_feedback_, PIT_MOTOR_CMD);
    }

    if (motor_yaw_big_ == nullptr)
    {
      motor_yaw_->Disable();
      return;
    }

    const auto YAW_MOTOR_CMD =
        Motor::MotorCmd({.mode = Motor::ControlMode::MODE_TORQUE, .torque = out_yaw});
    const auto YAW_BIG_MOTOR_CMD =
        Motor::MotorCmd({.mode = Motor::ControlMode::MODE_TORQUE, .torque = out_yaw_big});
    motor_control(motor_yaw_, motor_yaw_feedback_, YAW_MOTOR_CMD);
    motor_control(motor_yaw_big_, motor_yaw_big_feedback_, YAW_BIG_MOTOR_CMD);
  }

  /**
   * @brief 获取云台模式事件对象，激活 DoubleyawEvent 对应的事件 ID 即切换模式。
   *        Get the gimbal mode event object; activating the event ID of a DoubleyawEvent
   *        value switches the mode.
   *
   * @return 云台模式事件对象的引用。
   *         Reference to the gimbal mode event object.
   */
  LibXR::Event& GetEvent() { return gimbal_event_; }

 private:
  CMD& cmd_;
  LibXR::PID<float> pid_pit_angle_;
  LibXR::PID<float> pid_pit_omega_;
  Motor* motor_yaw_;
  Motor* motor_pit_;
  Motor* motor_yaw_big_;

  // LQR gain matrix K (2x4)
  // Control law:
  //   tau_big   = -K[0] * E  (negative feedback)
  //   tau_small = +K[1] * E  (positive feedback, due to opposite motor direction)
  // where E = [actual - target]
  //
  // State vector definition:
  //   E[0] = euler_.Yaw() - target_yaw       (endpoint angle error)
  //   E[1] = abs_angle_yaw_ - 0              (small yaw centering error)
  //   E[2] = -motor_yaw_big_feedback_.omega  (big yaw angular velocity)
  //   E[3] = gyro_data_.z() - target_yaw_dot_ (endpoint yaw rate error)
  //
  // Output: u = [tau_big, tau_small]^T
  //
  // Physical mapping (verified):
  //   Small yaw: positive torque → Euler angle increases
  //   Big yaw:   negative torque → Euler angle increases
  //
  // NOTE: This matrix is generated by tools/double_yaw_lqr_design.m.
  //       K[1][1] is constrained to zero there; do not edit it by hand.
  // 带结构约束的LQR：K[1][1] 固定为 0，其余 7 个增益在该约束下按
  // Q=diag(150,80,0.1,0.005)、R=diag(10,10) 重新优化。回中误差 E[1] 因此只进入
  // 大轴力矩，小轴力矩不再直接受回中误差影响（仍会通过 E[0]、E[3] 间接响应）。
  // 增益按固定目标模型设计，计入小轴电机对大轴的反作用力矩。
  // 跟踪时仅末端速度减去目标角速度，大轴速度保留为阻尼反馈。
  // 由 tools/double_yaw_lqr_design.m 生成；闭环极点最大模值 0.9770 < 1。
  static constexpr float YAW_LQR_K[2][4] = {
      {-2.474507469979f, 2.772854935500f, -0.393431411154f,
       -0.069884520571f},  // K[0]: tau_big = -K[0]*E
      {-3.132185766731f, 0.000000000000f, -0.098175909747f,
       -0.233227420622f},  // K[1]: tau_small = +K[1]*E
  };

  // System parameters for reference (kg·m²)
  static constexpr float J_YAW_SMALL = 0.005005765f;
  static constexpr float J_YAW_BIG = 0.02002f;

  Motor::Feedback motor_yaw_feedback_;
  Motor::Feedback motor_pit_feedback_;
  Motor::Feedback motor_yaw_big_feedback_{};

  CMD::GimbalCMD cmd_data_{};
  Eigen::Matrix<float, 3, 1> gyro_data_ = Eigen::Matrix<float, 3, 1>::Zero();
  LibXR::EulerAngle<float> euler_;

  LibXR::Event gimbal_event_;
  DoubleyawEvent current_mode_ = DoubleyawEvent::SET_MODE_RELAX;

  LibXR::Topic topic_yaw_angle_ = LibXR::Topic::CreateTopic<float>("yawmotor_angle");
  LibXR::Topic topic_pit_angle_ = LibXR::Topic::CreateTopic<float>("pitchmotor_angle");

  float pit_max_angle_ = 0.0f;
  float pit_min_angle_ = 0.0f;
  float pit_lc_ = 0.0f;
  float pit_theta_ = 0.0f;
  float target_pit_dot_ = 0.0f;
  float target_pit_ddot_ = 0.0f;
  float target_yaw_dot_ = 0.0f;  ///< 末端目标 yaw 角速度 (rad/s)
  float j_pit_ = 0.0f;
  LibXR::CycleValue<float> pit_zero_ = 0.0f;
  LibXR::CycleValue<float> yaw_zero_ = 0.0f;
  float patrol_range_ = 0.0f;
  float patrol_omega_ = 0.0f;
  float target_pit_cmd_ = 0.0f;
  LibXR::CycleValue<float> target_yaw_cmd_ = 0.0f;
  float abs_angle_yaw_ = 0.0f;
  float abs_angle_pit_ = 0.0f;
  float last_pit_omega_ = 0.0f;
  float reverse_flag_ = 1.0f;
  LibXR::MillisecondTimestamp patrol_start_time = 0.0f;
  float dt_ = 0.0f;
  LibXR::MicrosecondTimestamp last_online_time_;
  const char* euler_topic_name_;
  const char* gyro_topic_name_;
  const char* gimbal_cmd_topic_name_;
  Referee* referee_;
  LibXR::Thread thread_;

  TestData test_data_{};  ///< 双 yaw LQR 状态与请求力矩

  /**
   * @brief 把 pitch 电机角度上下限换算为欧拉角范围，并限制 pitch 目标；上下限均为 0
   * 时不限位。 Convert the pitch motor angle limits to an Euler angle range and clamp the
   *        pitch target; limiting is disabled when both limits are 0.
   *
   * @param target_pit 目标 pitch 角度 (rad)，被限幅后写回。
   *                   Target pitch angle (rad), clamped in place.
   * @param now_eulr_angle 当前 pitch 欧拉角 (rad)。
   *                       Current pitch Euler angle (rad).
   * @param now_motor_angle 当前 pitch 电机角度 (rad)。
   *                        Current pitch motor angle (rad).
   * @param motor_max 电机角度上限 (rad)。
   *                  Motor angle upper limit (rad).
   * @param motor_min 电机角度下限 (rad)。
   *                  Motor angle lower limit (rad).
   * @param sign 方向符号，电机角与欧拉角同向为 1，反向为 -1。
   *             Direction sign, 1 when the motor angle and the Euler angle have the same
   *             direction, -1 otherwise.
   */
  void PitchLimit(float& target_pit, float now_eulr_angle, float now_motor_angle,
                  float motor_max, float motor_min, float sign)
  {
    if ((motor_max == 0.0f) && (motor_min == 0.0f))
    {
      return;
    };

    LibXR::CycleValue<float> cycle_motor_min(motor_min);
    LibXR::CycleValue<float> cycle_motor_max(motor_max);

    float diff_min = cycle_motor_min - now_motor_angle;
    float diff_max = cycle_motor_max - now_motor_angle;
    float pitch_bound_0 = now_eulr_angle + diff_min / sign;
    float pitch_bound_1 = now_eulr_angle + diff_max / sign;

    float upper_bound = std::max(pitch_bound_0, pitch_bound_1);
    float lower_bound = std::min(pitch_bound_0, pitch_bound_1);
    target_pit = std::clamp(target_pit, lower_bound, upper_bound);
  }

  /**
   * @brief 计算 pitch 串级 PID、惯量前馈与重力补偿之和。
   *        Compute pitch torque from cascaded PID, inertia feedforward and gravity
   * compensation.
   */
  float SolvePitch()
  {
    const float PIT_ERROR = target_pit_cmd_ - euler_.Pitch();
    const float TARGET_PIT_OMEGA =
        pid_pit_angle_.Calculate(PIT_ERROR, 0.0f, dt_) + target_pit_dot_;
    const float INERTIA_TORQUE =
        JFeedforward(TARGET_PIT_OMEGA, last_pit_omega_, dt_, j_pit_) +
        j_pit_ * target_pit_ddot_;
    const float GRAVITY_TORQUE = -pit_lc_ * sinf(euler_.Pitch() + pit_theta_);
    const float FEEDBACK_TORQUE =
        pid_pit_omega_.Calculate(TARGET_PIT_OMEGA, gyro_data_.y(), dt_);
    last_pit_omega_ = TARGET_PIT_OMEGA;
    return INERTIA_TORQUE + FEEDBACK_TORQUE + GRAVITY_TORQUE;
  }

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
   * @note 状态反馈控制律:
   *         tau_big   = -K[0] * E  (负反馈)
   *         tau_small = +K[1] * E  (正反馈，因电机方向相反)
   *       状态向量定义: E = [actual - target] (统一定义)
   *       固定底座，小轴期望回中，末端跟踪目标角度和角速度。
   *
   *       物理映射: 小yaw正力矩→Euler增大, 大yaw负力矩→Euler增大
   */
  void SolveYawLqr(float& tau_big, float& tau_small,
                   const LibXR::CycleValue<float>& target_yaw)
  {
    // 构建状态向量 E = [e_psi, e_qs, qb_dot, psi_dot - psi_dot_ref]
    // 误差定义: actual - target (统一定义)
    // 注意：使用 CycleValue 包装 euler_.Yaw() 以正确处理跨圈归一化
    // E[2] 取反：大轴编码器方向与物理角速度定义相反（负编码器读数→Euler yaw增大）
    // E[3]：陀螺仪 z 轴与上位机目标角速度均以 Euler yaw 增大为正
    const float E[4] = {
        LibXR::CycleValue<float>(euler_.Yaw()) -
            target_yaw,                   // E[0]: 末端角误差（归一化到[-π,π]）
        abs_angle_yaw_,                   // E[1]: 小轴回中误差 (target=0)
        -motor_yaw_big_feedback_.omega,   // E[2]: 大轴物理角速度（取反，正值→Euler增大）
        gyro_data_.z() - target_yaw_dot_  // E[3]: 末端角速度误差
    };

    // 保存状态向量到测试数据
    test_data_.state_e0 = E[0];
    test_data_.state_e1 = E[1];
    test_data_.state_e2 = E[2];
    test_data_.state_e3 = E[3];

    // 状态反馈控制律:
    //   tau_big   = -K[0] * E (负反馈)
    //   tau_small = +K[1] * E (正反馈，因电机方向相反)
    tau_big = -(YAW_LQR_K[0][0] * E[0] + YAW_LQR_K[0][1] * E[1] + YAW_LQR_K[0][2] * E[2] +
                YAW_LQR_K[0][3] * E[3]);
    tau_small = YAW_LQR_K[1][0] * E[0] + YAW_LQR_K[1][1] * E[1] + YAW_LQR_K[1][2] * E[2] +
                YAW_LQR_K[1][3] * E[3];

    test_data_.lqr_tau_big = tau_big;
    test_data_.lqr_tau_small = tau_small;
  }

  /**
   * @brief 计算转动惯量前馈 J * (target_omega - last_omega) / dt。
   *        Compute the moment-of-inertia feedforward J * (target_omega - last_omega) /
   * dt.
   *
   * @param target_omega 目标角速度 (rad/s)。
   *                     Target angular velocity (rad/s).
   * @param last_omega 上一次的目标角速度 (rad/s)。
   *                   Previous target angular velocity (rad/s).
   * @param dt 控制周期 (s)。
   *            Control period (s).
   * @param inertia 转动惯量 (kg·m^2)。
   *          Moment of inertia (kg·m^2).
   * @return 前馈力矩。
   *         Feedforward torque.
   */
  static float JFeedforward(float target_omega, float last_omega, float dt, float inertia)
  {
    if (dt <= 0.0f)
    {
      return 0.0f;
    }
    return inertia * (target_omega - last_omega) / dt;
  }

  /**
   * @brief 切换云台模式并更新目标与 pitch PID 状态。
   *        Switch the gimbal mode and update the targets and pitch PID state.
   *
   * @param gimbal_event 目标模式。
   *                     Target mode.
   */
  void SetMode(DoubleyawEvent gimbal_event)
  {
    if (gimbal_event == current_mode_)
    {
      return;
    };
    // SET_MODE_COMMON 与 SET_MODE_LOW_SENSITIVITY 之间切换时保持目标与 pitch PID 状态
    if ((current_mode_ == DoubleyawEvent::SET_MODE_COMMON &&
         gimbal_event == DoubleyawEvent::SET_MODE_LOW_SENSITIVITY) ||
        (current_mode_ == DoubleyawEvent::SET_MODE_LOW_SENSITIVITY &&
         gimbal_event == DoubleyawEvent::SET_MODE_COMMON))
    {
      current_mode_ = gimbal_event;
      return;
    }
    current_mode_ = gimbal_event;

    switch (gimbal_event)
    {
      case DoubleyawEvent::SET_MODE_RELAX:
        motor_yaw_->Disable();
        motor_pit_->Disable();
        if (motor_yaw_big_ != nullptr)
        {
          motor_yaw_big_->Disable();
        }
        pid_pit_angle_.Reset();
        pid_pit_omega_.Reset();
        last_pit_omega_ = 0.0f;
        target_pit_cmd_ = 0.0f;
        target_yaw_cmd_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        break;
      case DoubleyawEvent::SET_MODE_ZERO:
        pid_pit_angle_.Reset();
        pid_pit_omega_.Reset();
        last_pit_omega_ = 0.0f;
        target_pit_cmd_ = 0.0f;
        target_yaw_cmd_ = yaw_zero_;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        break;
      case DoubleyawEvent::SET_MODE_COMMON:
        target_pit_cmd_ = euler_.Pitch();
        target_yaw_cmd_ = euler_.Yaw();
        pid_pit_angle_.Reset();
        pid_pit_omega_.Reset();
        last_pit_omega_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        break;
      case DoubleyawEvent::SET_MODE_AUTOPATROL:
        patrol_start_time = LibXR::Timebase::GetMilliseconds();
        target_pit_cmd_ = euler_.Pitch();
        target_yaw_cmd_ = euler_.Yaw();

        pid_pit_angle_.Reset();
        pid_pit_omega_.Reset();
        last_pit_omega_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        break;
      case DoubleyawEvent::SET_MODE_LOW_SENSITIVITY:
        target_pit_cmd_ = euler_.Pitch();
        target_yaw_cmd_ = euler_.Yaw();
        pid_pit_angle_.Reset();
        pid_pit_omega_.Reset();
        last_pit_omega_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        break;
      default:
        break;
    }
  }

  /**
   * @brief 获取双 yaw LQR 测试数据。
   *        Get dual-yaw LQR test data.
   *
   * @return 测试数据结构体的常量引用
   */
  const TestData& GetTestData() const { return test_data_; }
};
