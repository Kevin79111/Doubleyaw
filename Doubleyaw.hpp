#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: Pitch 串级 PID 与双 Yaw LQR / Cascaded pitch PID and dual-yaw LQR
depends:
- id: QDU-Robomaster/CMD
  ref: same-or-dev
- id: QDU-Robomaster/Motor
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <initializer_list>

#include "CMD.hpp"
#include "Motor.hpp"
#include "cycle_value.hpp"
#include "event.hpp"
#include "libxr_time.hpp"
#include "mutex.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "topic.hpp"
#include "transform.hpp"

enum class DoubleyawEvent : uint8_t
{
  SET_MODE_RELAX,
  SET_MODE_COMMON,
  SET_MODE_AUTOPATROL,
  SET_MODE_LOW_SENSITIVITY
};

class Doubleyaw
{
 public:
  struct Param
  {
    uint32_t task_stack_depth;
    float pit_zero;             ///< Pitch encoder zero (rad), for telemetry only.
    float small_yaw_zero;       ///< Small-yaw mechanical center (rad) for the yaw LQR.
    float big_yaw_zero = 0.0f;  ///< Big-yaw encoder zero relative to the chassis (rad).
    LibXR::Thread::Priority thread_priority;
    const char* euler_topic_name;
    const char* gimbal_cmd_topic_name;
    LibXR::PID<float>::Param pid_pit_angle{};
    LibXR::PID<float>::Param pid_pit_omega{};
    float pit_max_angle = 0.0f;
    float pit_min_angle = 0.0f;
    float pit_lc = 0.0f;
    float pit_theta = 0.0f;  ///< Gravity compensation offset in FLU pitch (rad).
    float j_pit = 0.0f;
    float patrol_range = 0.0f;  ///< Pitch amplitude about the patrol center (mrad).
    float patrol_omega = 0.0f;  ///< Patrol angular frequency (rad/ms).
    bool reverse_flag = false;  ///< True when positive motor motion increases FLU pitch.
    const char* gyro_topic_name = "gimbal_gyro";
  };

  struct DecisionYawData
  {
    float relative_yaw;   ///< Small yaw relative to the big axis (rad).
    float big_yaw_angle;  ///< Big yaw relative to the chassis (rad).
  };
  static_assert(sizeof(DecisionYawData) == 8);

  struct TestData
  {
    float lqr_tau_big = 0.0f;  ///< Requested big-yaw torque before driver limits (N·m).
    float lqr_tau_small =
        0.0f;               ///< Requested small-yaw torque before driver limits (N·m).
    float state_e0 = 0.0f;  ///< End-effector yaw error (rad).
    float state_e1 = 0.0f;  ///< Small-yaw centering error (rad).
    float state_e2 = 0.0f;  ///< Big-yaw angular velocity (rad/s).
    float state_e3 = 0.0f;  ///< End-effector angular velocity error (rad/s).
    float yaw_accel_ff = 0.0f;  ///< Signed B2 increment (+small, −big) in N·m.
  };

  Doubleyaw(CMD& cmd, Motor& motor_pit, Motor& motor_yaw_small, Motor& motor_yaw_big,
            const Param& param)
      : cmd_(cmd),
        motor_pit_(motor_pit),
        motor_yaw_small_(motor_yaw_small),
        motor_yaw_big_(motor_yaw_big),
        pit_zero_(param.pit_zero),
        small_yaw_zero_(param.small_yaw_zero),
        big_yaw_zero_(param.big_yaw_zero),
        euler_topic_name_(param.euler_topic_name),
        gimbal_cmd_topic_name_(param.gimbal_cmd_topic_name),
        pid_pit_angle_(param.pid_pit_angle),
        pid_pit_omega_(param.pid_pit_omega),
        pit_max_angle_(param.pit_max_angle),
        pit_min_angle_(param.pit_min_angle),
        pit_lc_(param.pit_lc),
        pit_theta_(param.pit_theta),
        j_pit_(param.j_pit),
        patrol_amplitude_(param.patrol_range * 0.001f),
        patrol_omega_(param.patrol_omega * 1000.0f),
        pitch_direction_(param.reverse_flag ? 1.0f : -1.0f),
        gyro_topic_name_(param.gyro_topic_name)
  {
    auto relax = LibXR::Callback<uint32_t>::Create(
        [](bool, Doubleyaw* gimbal, uint32_t)
        { gimbal->RequestMode(DoubleyawEvent::SET_MODE_RELAX); }, this);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, relax);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, relax);

    auto set_mode = LibXR::Callback<uint32_t>::Create(
        [](bool, Doubleyaw* gimbal, uint32_t event_id)
        { gimbal->RequestMode(static_cast<DoubleyawEvent>(event_id)); }, this);
    for (const auto MODE :
         {DoubleyawEvent::SET_MODE_RELAX, DoubleyawEvent::SET_MODE_COMMON,
          DoubleyawEvent::SET_MODE_AUTOPATROL, DoubleyawEvent::SET_MODE_LOW_SENSITIVITY})
    {
      gimbal_event_.Register(static_cast<uint32_t>(MODE), set_mode);
    }

    thread_.Create(this, ThreadFunc, "GimbalThread", param.task_stack_depth,
                   param.thread_priority);
  }

  LibXR::Event& GetEvent() { return gimbal_event_; }

  const TestData& GetTestData() const { return test_data_; }

 private:
  static constexpr float GIMBAL_MAX_SPEED = static_cast<float>(LibXR::TWO_PI) * 2.0f;
  static constexpr float PATROL_YAW_SPEED = 1.0f;

  // End-effector inertia from tools/double_yaw_lqr_design.m (kg·m²).
  static constexpr float J_YAW_SMALL = 0.005005765f;
  static constexpr float YAW_ACCEL_FF_GAIN = 1.0f;
  static constexpr float YAW_ACCEL_FF_LIMIT = 0.1f;  // N·m per motor

  // Match the GM6020 and DM4310 driver limits at the configured 1:1 reduction.
  static constexpr float YAW_SMALL_TORQUE_LIMIT = 0.741f * 3.0f;  // N·m
  static constexpr float YAW_BIG_TORQUE_LIMIT = 10.0f;            // N·m
  static constexpr float YAW_SMALL_TEMP_LIMIT = 75.0f;            // °C
  static constexpr float YAW_BIG_TEMP_LIMIT = 90.0f;              // °C

  // E = [yaw tracking error, small-yaw centering error, big-yaw rate,
  //      gyro Z - target yaw rate].
  // tools/double_yaw_lqr_design.m constrains K[1][1] to zero so the centering
  // error acts directly on the big motor.
  // Feedback signs in motor coordinates: big = -K[0]*E, small = K[1]*E.
  static constexpr float YAW_LQR_K[2][4] = {
      {-19.428092361103f, 26.632001522395f, -1.165899262232f,
       -0.130609832176f},  // K[0]: tau_big = -K[0]*E
      {-13.426377710161f, 0.000000000000f, -0.053640884869f,
       -0.521069173360f},  // K[1]: tau_small = +K[1]*E
  };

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

    auto last_update = LibXR::Timebase::GetMicroseconds();
    while (true)
    {
      if (cmd_suber.Available())
      {
        gimbal->cmd_data_ = cmd_suber.GetData();
        cmd_suber.StartWaiting();
      }
      if (euler_suber.Available())
      {
        const auto EULER = euler_suber.GetData();
        gimbal->yaw_ = EULER.Yaw();
        gimbal->pitch_ = EULER.Pitch();
        euler_suber.StartWaiting();
      }

      if (gyro_suber.Available())
      {
        const auto GYRO = gyro_suber.GetData();
        gimbal->pitch_omega_ = GYRO.y();
        gimbal->yaw_omega_ = GYRO.z();
        gyro_suber.StartWaiting();
      }

      const float DT = gimbal->Update(last_update);
      gimbal->ApplyMode(gimbal->TakeMode());
      if (gimbal->current_mode_ != DoubleyawEvent::SET_MODE_RELAX)
      {
        gimbal->ParseCMD(DT);
      }
      gimbal->Control(DT);
      LibXR::Thread::Sleep(2);
    }
  }

  float Update(LibXR::MicrosecondTimestamp& last_update)
  {
    motor_yaw_small_.Update();
    motor_pit_.Update();
    motor_yaw_small_feedback_ = motor_yaw_small_.GetFeedback();
    motor_pit_feedback_ = motor_pit_.GetFeedback();
    motor_yaw_big_.Update();
    motor_yaw_big_feedback_ = motor_yaw_big_.GetFeedback();

    const auto NOW = LibXR::Timebase::GetMicroseconds();
    const float DT = (NOW - last_update).ToSecondf();
    last_update = NOW;

    abs_angle_yaw_ = motor_yaw_small_feedback_.abs_angle - small_yaw_zero_;
    big_yaw_angle_ = big_yaw_zero_ - motor_yaw_big_feedback_.abs_angle;
    // Helm uses the negative joint sum. Wrap once after combining both angles.
    relative_yaw_ = LibXR::CycleValue<float>(-big_yaw_angle_ - abs_angle_yaw_) - 0.0f;
    float abs_angle_pit = motor_pit_feedback_.abs_angle - pit_zero_;
    topic_yaw_angle_.Publish(relative_yaw_);
    topic_pit_angle_.Publish(abs_angle_pit);

    DecisionYawData decision_yaw{
        .relative_yaw = abs_angle_yaw_,
        .big_yaw_angle = big_yaw_angle_,
    };
    topic_decision_yaw_.Publish(decision_yaw);
    return DT;
  }

  void UpdatePatrol(float dt)
  {
    // Start a new sweep at the measured position, including after loss of tracking.
    if (!patrol_active_)
    {
      patrol_center_ = pitch_;
      patrol_phase_ = 0.0f;
      patrol_active_ = true;
    }
    else
    {
      patrol_phase_ += patrol_omega_ * dt;
    }

    const float TRIANGLE = (2.0f / static_cast<float>(LibXR::PI)) *
                           std::asin(std::sin(patrol_phase_.Value()));
    target_pit_cmd_ = patrol_center_ - patrol_amplitude_ * TRIANGLE;
    target_yaw_cmd_ += PATROL_YAW_SPEED * dt;
  }

  void ParseCMD(float dt)
  {
    target_yaw_dot_ = 0.0f;
    target_yaw_ddot_ = 0.0f;
    target_pit_dot_ = 0.0f;
    target_pit_ddot_ = 0.0f;
    if (cmd_.GetCtrlMode() == CMD::Mode::CMD_OP_CTRL)
    {
      const float SCALE =
          current_mode_ == DoubleyawEvent::SET_MODE_LOW_SENSITIVITY ? 0.1f : 1.0f;
      target_yaw_cmd_ += cmd_data_.yaw * dt * GIMBAL_MAX_SPEED * SCALE;
      target_pit_cmd_ += cmd_data_.pit * dt * GIMBAL_MAX_SPEED * SCALE;
    }
    else if (cmd_.GetAIGimbalStatus())
    {
      target_yaw_cmd_ = cmd_data_.yaw;
      if (std::isfinite(cmd_data_.yaw_dot))
      {
        target_yaw_dot_ = cmd_data_.yaw_dot;
      }
      if (std::isfinite(cmd_data_.yaw_ddot))
      {
        target_yaw_ddot_ = cmd_data_.yaw_ddot;
      }
      target_pit_cmd_ = cmd_data_.pit;
      target_pit_dot_ = cmd_data_.pit_dot;
      target_pit_ddot_ = cmd_data_.pit_ddot;
    }
    else if (current_mode_ == DoubleyawEvent::SET_MODE_AUTOPATROL)
    {
      UpdatePatrol(dt);
      return;
    }
    else
    {
      target_yaw_cmd_ += cmd_data_.yaw * dt * GIMBAL_MAX_SPEED;
      target_pit_cmd_ += cmd_data_.pit * dt * GIMBAL_MAX_SPEED;
    }
    patrol_active_ = false;
  }

  float YawAccelerationFeedforward(float tau_big, float tau_small) const
  {
    // Both drives must accept torque for the reaction compensation to work.
    if (target_yaw_ddot_ == 0.0f || motor_yaw_small_feedback_.state != 1 ||
        motor_yaw_big_feedback_.state != 1 ||
        motor_yaw_small_feedback_.temp > YAW_SMALL_TEMP_LIMIT ||
        motor_yaw_big_feedback_.temp > YAW_BIG_TEMP_LIMIT)
    {
      return 0.0f;
    }

    // Reserve feedback torque first and limit both increments together.
    const float LIMIT =
        std::min({YAW_ACCEL_FF_LIMIT, YAW_SMALL_TORQUE_LIMIT - std::abs(tau_small),
                  YAW_BIG_TORQUE_LIMIT - std::abs(tau_big)});
    if (LIMIT <= 0.0f)
    {
      return 0.0f;
    }
    return std::clamp(YAW_ACCEL_FF_GAIN * J_YAW_SMALL * target_yaw_ddot_, -LIMIT, LIMIT);
  }

  void SolveYawLqr(float& tau_big, float& tau_small)
  {
    const float E[4] = {
        LibXR::CycleValue<float>(yaw_) - target_yaw_cmd_,
        abs_angle_yaw_,
        -motor_yaw_big_feedback_.omega,
        yaw_omega_ - target_yaw_dot_,
    };
    const auto DOT = [&E](const float (&gain)[4])
    { return gain[0] * E[0] + gain[1] * E[1] + gain[2] * E[2] + gain[3] * E[3]; };
    const float BIG_FB = -DOT(YAW_LQR_K[0]);
    const float SMALL_FB = DOT(YAW_LQR_K[1]);
    const float ACCEL_FF = YawAccelerationFeedforward(BIG_FB, SMALL_FB);
    // B2: cancel the small motor's added reaction torque in big-motor coordinates.
    tau_big = BIG_FB - ACCEL_FF;
    tau_small = SMALL_FB + ACCEL_FF;
    test_data_ = {
        .lqr_tau_big = tau_big,
        .lqr_tau_small = tau_small,
        .state_e0 = E[0],
        .state_e1 = E[1],
        .state_e2 = E[2],
        .state_e3 = E[3],
        .yaw_accel_ff = ACCEL_FF,
    };
  }

  static void SendTorque(Motor& motor, const Motor::Feedback& feedback, float torque)
  {
    if (feedback.state == 0)
    {
      motor.Enable();
    }
    else if (feedback.state != 1)
    {
      motor.ClearError();
    }
    else
    {
      motor.Control(
          Motor::MotorCmd({.mode = Motor::ControlMode::MODE_TORQUE, .torque = torque}));
    }
  }

  void DisableMotors()
  {
    motor_yaw_small_.Disable();
    motor_pit_.Disable();
    motor_yaw_big_.Disable();
  }

  void LimitPitch()
  {
    if (pit_min_angle_ == 0.0f && pit_max_angle_ == 0.0f)
    {
      return;
    }

    const float ENCODER = motor_pit_feedback_.abs_angle;
    const float MIN_BOUND =
        pitch_ + (LibXR::CycleValue<float>(pit_min_angle_) - ENCODER) / pitch_direction_;
    const float MAX_BOUND =
        pitch_ + (LibXR::CycleValue<float>(pit_max_angle_) - ENCODER) / pitch_direction_;
    target_pit_cmd_ = std::clamp(target_pit_cmd_, std::min(MIN_BOUND, MAX_BOUND),
                                 std::max(MIN_BOUND, MAX_BOUND));
  }

  float SolvePitch(float dt)
  {
    const float PIT_ERROR = target_pit_cmd_ - pitch_;
    const float TARGET_OMEGA =
        pid_pit_angle_.Calculate(PIT_ERROR, 0.0f, dt) + target_pit_dot_;
    const float INERTIA_TORQUE =
        (dt > 0.0f ? j_pit_ * (TARGET_OMEGA - last_pit_omega_) / dt : 0.0f) +
        j_pit_ * target_pit_ddot_;
    const float GRAVITY_TORQUE = -pit_lc_ * std::sin(pitch_ + pit_theta_);
    const float FEEDBACK_TORQUE =
        pid_pit_omega_.Calculate(TARGET_OMEGA, pitch_omega_, dt);
    last_pit_omega_ = TARGET_OMEGA;
    return INERTIA_TORQUE + FEEDBACK_TORQUE + GRAVITY_TORQUE;
  }

  void Control(float dt)
  {
    // Keep diagnostics available in RELAX without sending either yaw torque.
    float tau_big = 0.0f;
    float tau_small = 0.0f;
    SolveYawLqr(tau_big, tau_small);
    if (current_mode_ == DoubleyawEvent::SET_MODE_RELAX)
    {
      DisableMotors();
      return;
    }

    LimitPitch();
    // The controller and feedforward use FLU. Convert the total torque to motor axes.
    SendTorque(motor_pit_, motor_pit_feedback_, pitch_direction_ * SolvePitch(dt));
    SendTorque(motor_yaw_small_, motor_yaw_small_feedback_, tau_small);
    SendTorque(motor_yaw_big_, motor_yaw_big_feedback_, tau_big);
  }

  // DR16 and CMD deliver their events synchronously from their own tasks.
  void RequestMode(DoubleyawEvent mode)
  {
    LibXR::Mutex::LockGuard lock(mode_mutex_);
    requested_mode_ = mode;
    if (mode == DoubleyawEvent::SET_MODE_RELAX)
    {
      // A later request must still allow one full disabled control cycle.
      relax_pending_ = true;
    }
  }

  DoubleyawEvent TakeMode()
  {
    LibXR::Mutex::LockGuard lock(mode_mutex_);
    if (!cmd_.Online())
    {
      requested_mode_ = DoubleyawEvent::SET_MODE_RELAX;
    }
    if (relax_pending_)
    {
      relax_pending_ = false;
      return DoubleyawEvent::SET_MODE_RELAX;
    }
    return requested_mode_;
  }

  void ApplyMode(DoubleyawEvent gimbal_event)
  {
    if (gimbal_event == current_mode_)
    {
      return;
    }
    const bool KEEP_TARGET = (current_mode_ == DoubleyawEvent::SET_MODE_COMMON &&
                              gimbal_event == DoubleyawEvent::SET_MODE_LOW_SENSITIVITY) ||
                             (current_mode_ == DoubleyawEvent::SET_MODE_LOW_SENSITIVITY &&
                              gimbal_event == DoubleyawEvent::SET_MODE_COMMON);
    current_mode_ = gimbal_event;
    if (KEEP_TARGET)
    {
      return;
    }

    pid_pit_angle_.Reset();
    pid_pit_omega_.Reset();
    last_pit_omega_ = 0.0f;
    target_yaw_dot_ = 0.0f;
    target_yaw_ddot_ = 0.0f;
    target_pit_dot_ = 0.0f;
    target_pit_ddot_ = 0.0f;
    patrol_active_ = false;

    const bool RELAX = current_mode_ == DoubleyawEvent::SET_MODE_RELAX;
    target_yaw_cmd_ = RELAX ? 0.0f : yaw_;
    target_pit_cmd_ = RELAX ? 0.0f : pitch_;
  }

  CMD& cmd_;
  Motor& motor_pit_;
  Motor& motor_yaw_small_;
  Motor& motor_yaw_big_;
  Motor::Feedback motor_pit_feedback_{};
  Motor::Feedback motor_yaw_small_feedback_{};
  Motor::Feedback motor_yaw_big_feedback_{};

  const LibXR::CycleValue<float> pit_zero_;
  const LibXR::CycleValue<float> small_yaw_zero_;
  const LibXR::CycleValue<float> big_yaw_zero_;
  const char* euler_topic_name_;
  const char* gimbal_cmd_topic_name_;
  LibXR::PID<float> pid_pit_angle_;
  LibXR::PID<float> pid_pit_omega_;
  const float pit_max_angle_;
  const float pit_min_angle_;
  const float pit_lc_;
  const float pit_theta_;
  const float j_pit_;
  const float patrol_amplitude_;
  const float patrol_omega_;
  const float pitch_direction_;
  const char* gyro_topic_name_;
  LibXR::Topic topic_yaw_angle_ = LibXR::Topic::CreateTopic<float>("yawmotor_angle");
  LibXR::Topic topic_pit_angle_ = LibXR::Topic::CreateTopic<float>("pitchmotor_angle");
  LibXR::Topic::Domain decision_yaw_domain_{"decision_tx"};
  LibXR::Topic topic_decision_yaw_ =
      LibXR::Topic::CreateTopic<DecisionYawData>("decision_yaw", &decision_yaw_domain_);
  LibXR::Event gimbal_event_;
  LibXR::Mutex mode_mutex_;
  DoubleyawEvent requested_mode_ = DoubleyawEvent::SET_MODE_RELAX;
  bool relax_pending_ = false;
  DoubleyawEvent current_mode_ = DoubleyawEvent::SET_MODE_RELAX;
  LibXR::Thread thread_;

  CMD::GimbalCMD cmd_data_{};
  float yaw_ = 0.0f;
  float pitch_ = 0.0f;
  float yaw_omega_ = 0.0f;
  float target_yaw_dot_ = 0.0f;
  float target_yaw_ddot_ = 0.0f;  ///< Target end-effector yaw acceleration (rad/s²).
  float pitch_omega_ = 0.0f;
  float target_pit_cmd_ = 0.0f;
  float target_pit_dot_ = 0.0f;
  float target_pit_ddot_ = 0.0f;
  float last_pit_omega_ = 0.0f;
  bool patrol_active_ = false;
  float patrol_center_ = 0.0f;
  LibXR::CycleValue<float> patrol_phase_ = 0.0f;
  LibXR::CycleValue<float> target_yaw_cmd_ = 0.0f;
  float abs_angle_yaw_ = 0.0f;  ///< Small yaw relative to the big axis (rad).
  float big_yaw_angle_ = 0.0f;  ///< Big yaw relative to the chassis (rad).
  float relative_yaw_ = 0.0f;   ///< Helm control angle in [-pi, pi) rad.
  TestData test_data_{};
};
