#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 双 Yaw 云台 LQR 控制 / Dual-yaw gimbal LQR control
depends:
- id: QDU-Robomaster/CMD
  ref: same-or-dev
- id: QDU-Robomaster/Motor
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <cstdint>
#include <initializer_list>

#include "CMD.hpp"
#include "Motor.hpp"
#include "cycle_value.hpp"
#include "event.hpp"
#include "libxr_time.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "topic.hpp"
#include "transform.hpp"

enum class DoubleyawEvent : uint8_t
{
  SET_MODE_RELAX,
  SET_MODE_COMMON,
  SET_MODE_AUTOPATROL,
  SET_MODE_LOW_SENSITIVITY,
  SET_MODE_ZERO
};

class Doubleyaw
{
 public:
  struct Param
  {
    uint32_t task_stack_depth;
    float pit_zero;  ///< Pitch encoder zero (rad), for telemetry only.
    float yaw_zero;  ///< Small-yaw mechanical zero and the ZERO mode target (rad).
    LibXR::Thread::Priority thread_priority;
    const char* euler_topic_name;
    const char* gimbal_cmd_topic_name;
  };

  struct TestData
  {
    float lqr_tau_big = 0.0f;  ///< Requested big-yaw torque before driver limits (N·m).
    float lqr_tau_small =
        0.0f;               ///< Requested small-yaw torque before driver limits (N·m).
    float state_e0 = 0.0f;  ///< End-effector yaw error (rad).
    float state_e1 = 0.0f;  ///< Small-yaw centering error (rad).
    float state_e2 = 0.0f;  ///< Big-yaw angular velocity (rad/s).
    float state_e3 = 0.0f;  ///< Small-yaw relative angular velocity (rad/s).
  };

  Doubleyaw(CMD& cmd, Motor& motor_pit, Motor& motor_yaw_small, Motor& motor_yaw_big,
            const Param& param)
      : cmd_(cmd),
        motor_pit_(motor_pit),
        motor_yaw_small_(motor_yaw_small),
        motor_yaw_big_(motor_yaw_big),
        pit_zero_(param.pit_zero),
        yaw_zero_(param.yaw_zero),
        euler_topic_name_(param.euler_topic_name),
        gimbal_cmd_topic_name_(param.gimbal_cmd_topic_name)
  {
    auto relax = LibXR::Callback<uint32_t>::Create(
        [](bool, Doubleyaw* gimbal, uint32_t)
        { gimbal->SetMode(DoubleyawEvent::SET_MODE_RELAX); }, this);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, relax);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, relax);

    auto set_mode = LibXR::Callback<uint32_t>::Create(
        [](bool, Doubleyaw* gimbal, uint32_t event_id)
        { gimbal->SetMode(static_cast<DoubleyawEvent>(event_id)); }, this);
    for (const auto MODE :
         {DoubleyawEvent::SET_MODE_RELAX, DoubleyawEvent::SET_MODE_COMMON,
          DoubleyawEvent::SET_MODE_AUTOPATROL, DoubleyawEvent::SET_MODE_LOW_SENSITIVITY,
          DoubleyawEvent::SET_MODE_ZERO})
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

  // E = [yaw tracking error, small-yaw centering error, big/small rates].
  // Motor command signs differ: tau_big = -K[0]*E, tau_small = K[1]*E.
  static constexpr float YAW_LQR_K[2][4] = {
      {-2.323522284372f, 1.670914842812f, -0.407588133233f, -0.007704269326f},
      {-3.794733168019f, -3.469803428231f, -0.139527651006f, -0.494362137840f},
  };

  static void ThreadFunc(Doubleyaw* gimbal)
  {
    LibXR::Topic::ASyncSubscriber<CMD::GimbalCMD> cmd_suber(
        gimbal->gimbal_cmd_topic_name_);
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler_suber(
        gimbal->euler_topic_name_);
    cmd_suber.StartWaiting();
    euler_suber.StartWaiting();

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
        gimbal->yaw_ = euler_suber.GetData().Yaw();
        euler_suber.StartWaiting();
      }

      const float DT = gimbal->Update(last_update);
      gimbal->ParseCMD(DT);
      gimbal->Control();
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

    abs_angle_yaw_ = motor_yaw_small_feedback_.abs_angle - yaw_zero_;
    float abs_angle_pit = motor_pit_feedback_.abs_angle - pit_zero_;
    topic_yaw_angle_.Publish(abs_angle_yaw_);
    topic_pit_angle_.Publish(abs_angle_pit);
    return DT;
  }

  void ParseCMD(float dt)
  {
    if (current_mode_ == DoubleyawEvent::SET_MODE_ZERO)
    {
      target_yaw_cmd_ = yaw_zero_;
    }
    else if (cmd_.GetCtrlMode() == CMD::Mode::CMD_OP_CTRL)
    {
      const float SCALE =
          current_mode_ == DoubleyawEvent::SET_MODE_LOW_SENSITIVITY ? 0.1f : 1.0f;
      target_yaw_cmd_ += cmd_data_.yaw * dt * GIMBAL_MAX_SPEED * SCALE;
    }
    else if (cmd_.GetAIGimbalStatus())
    {
      target_yaw_cmd_ = cmd_data_.yaw;
    }
    else if (current_mode_ == DoubleyawEvent::SET_MODE_AUTOPATROL)
    {
      target_yaw_cmd_ += PATROL_YAW_SPEED * dt;
    }
    else
    {
      target_yaw_cmd_ -= cmd_data_.yaw * dt * GIMBAL_MAX_SPEED;
    }
  }

  void SolveYawLqr(float& tau_big, float& tau_small)
  {
    const float E[4] = {
        LibXR::CycleValue<float>(yaw_) - target_yaw_cmd_,
        abs_angle_yaw_,
        -motor_yaw_big_feedback_.omega,
        motor_yaw_small_feedback_.omega,
    };
    const auto DOT = [&E](const float (&gain)[4])
    { return gain[0] * E[0] + gain[1] * E[1] + gain[2] * E[2] + gain[3] * E[3]; };
    tau_big = -DOT(YAW_LQR_K[0]);
    tau_small = DOT(YAW_LQR_K[1]);
    test_data_ = {
        .lqr_tau_big = tau_big,
        .lqr_tau_small = tau_small,
        .state_e0 = E[0],
        .state_e1 = E[1],
        .state_e2 = E[2],
        .state_e3 = E[3],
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

  void Control()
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

    if (current_mode_ == DoubleyawEvent::SET_MODE_ZERO)
    {
      motor_pit_.Relax();
    }
    else
    {
      // This product does not run a pitch closed loop.
      SendTorque(motor_pit_, motor_pit_feedback_, 0.0f);
    }
    SendTorque(motor_yaw_small_, motor_yaw_small_feedback_, tau_small);
    SendTorque(motor_yaw_big_, motor_yaw_big_feedback_, tau_big);
  }

  void SetMode(DoubleyawEvent gimbal_event)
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

    switch (current_mode_)
    {
      case DoubleyawEvent::SET_MODE_RELAX:
        DisableMotors();
        target_yaw_cmd_ = 0.0f;
        break;
      case DoubleyawEvent::SET_MODE_ZERO:
        target_yaw_cmd_ = yaw_zero_;
        break;
      case DoubleyawEvent::SET_MODE_COMMON:
      case DoubleyawEvent::SET_MODE_AUTOPATROL:
      case DoubleyawEvent::SET_MODE_LOW_SENSITIVITY:
        target_yaw_cmd_ = yaw_;
        break;
    }
  }

  CMD& cmd_;
  Motor& motor_pit_;
  Motor& motor_yaw_small_;
  Motor& motor_yaw_big_;
  Motor::Feedback motor_pit_feedback_{};
  Motor::Feedback motor_yaw_small_feedback_{};
  Motor::Feedback motor_yaw_big_feedback_{};

  const LibXR::CycleValue<float> pit_zero_;
  const LibXR::CycleValue<float> yaw_zero_;
  const char* euler_topic_name_;
  const char* gimbal_cmd_topic_name_;
  LibXR::Topic topic_yaw_angle_ = LibXR::Topic::CreateTopic<float>("yawmotor_angle");
  LibXR::Topic topic_pit_angle_ = LibXR::Topic::CreateTopic<float>("pitchmotor_angle");
  LibXR::Event gimbal_event_;
  DoubleyawEvent current_mode_ = DoubleyawEvent::SET_MODE_RELAX;
  LibXR::Thread thread_;

  CMD::GimbalCMD cmd_data_{};
  float yaw_ = 0.0f;
  LibXR::CycleValue<float> target_yaw_cmd_ = 0.0f;
  float abs_angle_yaw_ = 0.0f;
  TestData test_data_{};
};
