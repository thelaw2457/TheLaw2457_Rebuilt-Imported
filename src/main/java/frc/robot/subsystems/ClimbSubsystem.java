// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
// KILLIANS FIRST FRC CODE!!!!!!!!!!!

package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj.AnalogPotentiometer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;

public class ClimbSubsystem extends SubsystemBase {
  /** Creates a new IntakeSubsystem. */

  private final SparkMax m_climb = new SparkMax(/*idk*/ 10, MotorType.kBrushless);
  private final AnalogPotentiometer liftPot = new AnalogPotentiometer(3,27,0);

  public ClimbSubsystem() {

    m_climb.configure(Configs.SparkConfigs.CLIMB_CONFIG, ResetMode.kResetSafeParameters , PersistMode.kPersistParameters);

  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    SmartDashboard.putNumber("Lift Pot", liftPot.get());
  }

  public void set(double climbspeed) {
    m_climb.set(climbspeed);
  }

  public void stop() {
    m_climb.stopMotor();

  }

  public double getPosition() {
    return liftPot.get();
  }

}
