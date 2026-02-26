// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.atounomous prime

package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;

public class ShooterSubsystem extends SubsystemBase {

  private final SparkMax m_shooterWheel = new SparkMax(1, MotorType.kBrushless);
  
  /** Creates a new ShooterSubsystem. */
  public ShooterSubsystem() {

    m_shooterWheel.configure(Configs.SparkConfigs.SHOOTER_WHEEL_CONFIG, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }

  public void set(double wheelSpeed) {
    m_shooterWheel.set(wheelSpeed);
  }

  private void setVelocity() {

  }

  public void stop() {
    m_shooterWheel.stopMotor();
  }

}
