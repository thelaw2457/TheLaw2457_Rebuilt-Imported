// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;

public class AgitatorSubsystem extends SubsystemBase {
  /** Creates a new AgitatorSubsystem. */

  private final SparkMax m_agitator = new SparkMax(17, MotorType.kBrushless);
  private final SparkMax m_agitator2 = new SparkMax(19, MotorType.kBrushless);
   
  public AgitatorSubsystem() {

 m_agitator.configure(Configs.SparkConfigs.AGITATOR_CONFIG, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
 m_agitator2.configure(Configs.SparkConfigs.AGITATOR2_CONFIG, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    
  }

  public void set(double agitatorspeed){
  m_agitator.set(agitatorspeed);
  m_agitator2.set(agitatorspeed);

  }

  public void stop(){
    m_agitator.stopMotor();
    m_agitator2.stopMotor();
  }


}
