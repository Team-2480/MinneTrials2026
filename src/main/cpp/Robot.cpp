// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <ctre/phoenix/motorcontrol/can/WPI_TalonSRX.h>
#include <frc/Joystick.h>
#include <frc/TimedRobot.h>
#include <frc/XboxController.h>
#include <frc/drive/DifferentialDrive.h>
#include <frc/motorcontrol/MotorController.h>
#include <wpi/print.h>

#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/controls/Follower.hpp>
#include <ctre/phoenix6/core/CoreTalonFX.hpp>
#include <ctre/phoenix6/signals/SpnEnums.hpp>

using namespace ctre::phoenix6;
using namespace ctre::phoenix6::controls;
using namespace ctre::phoenix6::signals;
using namespace ctre::phoenix6::configs;

class Robot : public frc::TimedRobot {
  ctre::phoenix6::hardware::TalonFX m_leftLeader{1};
  ctre::phoenix6::hardware::TalonFX m_leftFollower{2};
  ctre::phoenix6::hardware::TalonFX m_rightLeader{3};
  ctre::phoenix6::hardware::TalonFX m_rightFollower{4};
  ctre::phoenix6::hardware::TalonFX m_elevator{5};
  ctre::phoenix::motorcontrol::can::WPI_TalonSRX m_intake{6};

  frc::DifferentialDrive m_robotDrive{
      [&](double output) { m_leftLeader.Set(output); },
      [&](double output) { m_rightLeader.Set(output); }};

  frc::Joystick m_driverJoystick{0};
  frc::XboxController m_driverController{1};
  int motorTicks = 0;
  bool motorUp = false;
  bool motorDown = false;
  int motorlevel = 0;

 public:
  // We need to invert one side of the drivetrain so that positive voltages
  // result in both sides moving forward. Depending on how your robot's
  // gearbox is constructed, you might have to invert the left side instead.

  int ticks = 0;
  void TeleopPeriodic() override {
    ticks++;

    if (m_driverController.GetXButtonPressed()) {
      wpi::print("x is pressed\n");
      wpi::print("out in code here up down\n");
    }

    if (m_driverController.GetYButtonPressed()) {
      if (motorUp == false && motorDown == false && motorlevel < 1) {
        wpi::print("motor spin up\n");
        motorUp = true;
        motorlevel++;
      }
    }
    if (motorUp == true) {
      motorTicks++;
      // add code to make the motor actually go up
      m_elevator.Set(0.25);
      if (motorTicks == 89) {
        wpi::print("motor stop\n");
        motorUp = false;
        motorTicks = 0;
        // add code to make motor stop
        m_elevator.Set(0);
      }
    }

    if (m_driverController.GetAButton()) {
      if (motorUp == false && motorDown == false && motorlevel > 0) {
        wpi::print("motor spin down\n");
        motorDown = true;
        motorlevel--;
      }
    }
    if (motorDown == true) {
      motorTicks++;
      m_elevator.Set(-0.25);
      if (motorTicks == 79) {
        wpi::print("motor stop\n");
        motorTicks = 0;
        motorDown = false;
        m_elevator.Set(0);
      }
    }

    if (m_driverController.GetLeftBumperButton()) {
      m_elevator.Set(-0.05);
    } else if (m_driverController.GetRightBumperButton()) {
      m_elevator.Set(0.05);
    } else if (motorUp == false && motorDown == false) {
      m_elevator.Set(0.0125);
    }

    if (m_driverController.GetRightTriggerAxis() == 0) {
      m_intake.Set(ctre::phoenix::motorcontrol::ControlMode::PercentOutput,
                   m_driverController.GetLeftTriggerAxis() / 2);  // outtake
    }
    if (m_driverController.GetLeftTriggerAxis() == 0) {
      m_intake.Set(ctre::phoenix::motorcontrol::ControlMode::PercentOutput,
                   m_driverController.GetRightTriggerAxis() / -2);  // intake
      wpi::print("{}\n", m_driverController.GetRightTriggerAxis());
      // wpi::print("{}\n", m_driverController.GetRightTriggerAxis());
    }

    // anti centerfugal mechanism
    if ((m_leftLeader.Get() > 0.1 && m_rightLeader.Get() > 0.1) ||
        (m_leftLeader.Get() < -0.1 && m_rightLeader.Get() < -0.1)) {
      m_intake.Set(ctre::phoenix::motorcontrol::ControlMode::PercentOutput,
                   -0.25);
      // printf("Right: %f, Left: %f\n", m_rightLeader.Get(),
      // m_leftLeader.Get());
    }

    double rotation = m_driverJoystick.GetY();
    double forward = m_driverJoystick.GetZ();

    if (m_driverJoystick.GetTrigger() == true) {
      forward /= 2;
      rotation /= 2;
    }

    m_robotDrive.ArcadeDrive(forward / 1.5, rotation / 2);
  }

 private:
  /**
   * Configure all four motors
   */
  void ConfigureMotors() {
    // Create a configuration object
    TalonFXConfiguration cfg;

    // Talon configuration options can be found in the CTRE Phoenix6
    // documentation Based on the documentation we need to set the PID values
    // for velocity control mode
    cfg.Slot0.kP = 0.1;
    cfg.Slot0.kI = 0.0;
    cfg.Slot0.kD = 0.0;

    cfg.MotorOutput.Inverted = InvertedValue::CounterClockwise_Positive;

    // TODO: Set other PID values as needed

    // Apply the configuration to all four motors
    m_leftLeader.GetConfigurator().Apply(cfg);
    m_leftFollower.GetConfigurator().Apply(cfg);
    m_rightLeader.GetConfigurator().Apply(cfg);
    m_rightFollower.GetConfigurator().Apply(cfg);
    m_elevator.GetConfigurator().Apply(cfg);

    m_leftFollower.SetControl(Follower{m_leftLeader.GetDeviceID(), false});
    m_rightFollower.SetControl(
        Follower{m_rightFollower.GetDeviceID(),
                 false});  // Is the right follower following the follower?

    // m_leftLeader.SetInverted(InvertedValue::CounterClockwise_Positive);
    // m_leftFollower.SetInverted(InvertedValue::CounterClockwise_Positive);
    // m_rightLeader.SetInverted(-InvertedValue::Clockwise_Positive);
    // m_rightFollower.SetInverted(-InvertedValue::Clockwise_Positive);

    m_leftLeader.SetNeutralMode(NeutralModeValue::Brake);
    m_leftFollower.SetNeutralMode(NeutralModeValue::Brake);
    m_rightLeader.SetNeutralMode(NeutralModeValue::Brake);
    m_rightFollower.SetNeutralMode(NeutralModeValue::Brake);
    m_elevator.SetNeutralMode(NeutralModeValue::Brake);
  }
  void AutonomousInit() override
  {
    wpi::print("auto start\n");
  }
  void AutonomousPeriodic() override
  {
    if (true) //LEFT SIDE
    {
      ticks++;
      if (ticks <= 50)
      {
        m_robotDrive.TankDrive(0.3, 0.3, true); //turn clockwise
      }
      else if (ticks <= 74)
      {
        m_robotDrive.TankDrive(0.5, -0.5, true); //forward
      }
      else if (ticks <= 124)
      {
        m_robotDrive.TankDrive(-0.3, -0.3, true); //turn counterclockwise
      }
      else if (ticks <= 152)
      {
        m_robotDrive.TankDrive(0.5, -0.5, true); //forward
      }
      else if (ticks <= 202)
      {
        m_robotDrive.TankDrive(-0.3, -0.3, true); //turn counterclockwise
      }
      else if (ticks <= 244)
      {
        m_robotDrive.TankDrive(0.5, -0.5, true); //forward
      }
      else if (ticks <= 294)
      {
        m_robotDrive.TankDrive(0.3, 0.3, true); //turn clockwise
      }
      else if (ticks <= 357)
      {
        m_robotDrive.TankDrive(0.5, -0.5, true); //forward
      }
      else if (ticks <= 407)
      {
        m_intake.Set(ctre::phoenix::motorcontrol::ControlMode::PercentOutput, -0.4); //in
      }
      else if (ticks <= 470)
      {
        m_robotDrive.TankDrive(-0.5, 0.5, true); //backward
      }
      else if (ticks <= 520)
      {
        m_robotDrive.TankDrive(0.3, 0.3, true); //turn clockwise
      }
      else if (ticks <= 562)
      {
        m_robotDrive.TankDrive(0.5, -0.5, true); //forward
      }
      else if (ticks <= 612)
      {
        m_robotDrive.TankDrive(-0.3, -0.3, true); //turn counterclockwise
      }
      else if (ticks <= 701)
      {
        m_elevator.Set(0.25); //elevator go up
        motorlevel = 1;
      }
      else if (ticks <= 750)
      {
        m_intake.Set(ctre::phoenix::motorcontrol::ControlMode::PercentOutput, 0.4); //out
      }
    }
    else //RIGHT SIDE
    {
      ticks++;
      if (ticks <= 50)
      {
        m_robotDrive.TankDrive(-0.3, -0.3, true); //turn counterclockwise
      }
      else if (ticks <= 74)
      {
        m_robotDrive.TankDrive(0.5, -0.5, true); //forward
      }
      else if (ticks <= 124)
      {
        m_robotDrive.TankDrive(0.3, 0.3, true); //turn clockwise
      }
      else if (ticks <= 152)
      {
        m_robotDrive.TankDrive(0.5, -0.5, true); //forward
      }
      else if (ticks <= 202)
      {
        m_robotDrive.TankDrive(0.3, 0.3, true); //turn clockwise
      }
      else if (ticks <= 244)
      {
        m_robotDrive.TankDrive(0.5, -0.5, true); //forward
      }
      else if (ticks <= 294)
      {
        m_robotDrive.TankDrive(-0.3, -0.3, true); //turn counterclockwise
      }
      else if (ticks <= 357)
      {
        m_robotDrive.TankDrive(0.5, -0.5, true); //forward
      }
      else if (ticks <= 407)
      {
        m_intake.Set(ctre::phoenix::motorcontrol::ControlMode::PercentOutput, -0.4); //in
      }
      else if (ticks <= 470)
      {
        m_robotDrive.TankDrive(-0.5, 0.5, true); //backward
      }
      else if (ticks <= 520)
      {
        m_robotDrive.TankDrive(-0.3, -0.3, true); //turn counterclockwise
      }
      else if (ticks <= 562)
      {
        m_robotDrive.TankDrive(0.5, -0.5, true); //forward
      }
      else if (ticks <= 612)
      {
        m_robotDrive.TankDrive(0.3, 0.3, true); //turn clockwise
      }
      else if (ticks <= 701)
      {
        m_elevator.Set(0.25); //elevator go up
        motorlevel = 1;
      }
      else if (ticks <= 750)
      {
        m_intake.Set(ctre::phoenix::motorcontrol::ControlMode::PercentOutput, 0.4); //out
      }
    }
  }
};

#ifndef RUNNING_FRC_TESTS
int main() { return frc::StartRobot<Robot>(); }
#endif
