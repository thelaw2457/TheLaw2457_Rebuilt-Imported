// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;


import edu.wpi.first.wpilibj.DutyCycleEncoder;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;


public class IntakePivotSubsystem extends SubsystemBase {
  /** Creates a new IntakePivotSubsystem. */

  private final SparkMax m_pivot = new SparkMax(27, SparkMax.MotorType.kBrushless);
  private final DutyCycleEncoder pivotEncoder = new DutyCycleEncoder(0);

  public IntakePivotSubsystem() {
    m_pivot.configure(Configs.SparkConfigs.INTAKEPIVOT_CONFIG, ResetMode.kResetSafeParameters,PersistMode.kPersistParameters);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    SmartDashboard.putNumber("Pivot Pos", pivotEncoder.get());
  }

  public void set (double pivotSpeed) {
    m_pivot.set(pivotSpeed);
  }

  public void stop() {

    m_pivot.stopMotor();

  }

  public double getPosition() {
    return pivotEncoder.get();
  }

}
