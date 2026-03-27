// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
//KILLIANS FIRST FRC CODE!!!!!!!!!!!

package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;

public class IntakeSubsystem extends SubsystemBase {
  /** Creates a new IntakeSubsystem. */

  private final SparkFlex m_intake = new SparkFlex(18, MotorType.kBrushless);

  public IntakeSubsystem() {

    m_intake.configure(Configs.SparkConfigs.INTAKE_CONFIG, ResetMode.kResetSafeParameters , PersistMode.kPersistParameters);

  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }

  public void set(double intakespeed) {
    m_intake.set(intakespeed);
  }

  public void stop() {
    m_intake.stopMotor();


  }

}
