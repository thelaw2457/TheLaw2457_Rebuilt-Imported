// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.atounomous prime

package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;

public class ShooterSubsystem extends SubsystemBase {

  private final SparkFlex m_shooterWheel = new SparkFlex(62, MotorType.kBrushless);
  //private final SparkFlex m_shooterWheel2 = new SparkFlex(55, MotorType.kBrushless);
  private final SparkClosedLoopController m_controller = m_shooterWheel.getClosedLoopController();
  //private final SparkClosedLoopController m_controller2 = m_shooterWheel2.getClosedLoopController();
  
  /** Creates a new ShooterSubsystem. */
  public ShooterSubsystem() {

    m_shooterWheel.configure(Configs.SparkConfigs.SHOOTER_WHEEL_CONFIG, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
     //m_shooterWheel2.configure(Configs.SparkConfigs.SHOOTER_WHEEL_CONFIG, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    SmartDashboard.putNumber("Shooter RPM",
    m_shooterWheel.getEncoder().getVelocity());
    //m_shooterWheel2.getEncoder().getVelocity();
  }

  public void set(double wheelSpeed) {
    m_shooterWheel.set(wheelSpeed);
  }

  public void setVelocityWithFeedforward(double rpm, SimpleMotorFeedforward feedForward) {
    // Predictive voltage
    double voltage = feedForward.calculate(rpm);
    // Apply voltage directly
    m_shooterWheel.setVoltage(voltage);
    // m_shooterWheel2.setVoltage(voltage);
}

  public void setVelocity(double rpm) {
    m_controller.setReference(rpm, ControlType.kVelocity);
    // m_controller2.setReference(rpm, ControlType.kVelocity);
  }

  public void stop() {
    m_shooterWheel.stopMotor();
    // m_shooterWheel2.stopMotor();
  }

}
