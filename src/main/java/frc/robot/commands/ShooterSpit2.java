// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import com.revrobotics.spark.SparkBase.ControlType;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.ShooterSubsystem2;


public class ShooterSpit2 extends Command {

private ShooterSubsystem2 SHOOTSPIT;
private SimpleMotorFeedforward feedForward;
private double targetRPM;
 
  public ShooterSpit2(ShooterSubsystem2 shootspit, double velocity) {

    this.SHOOTSPIT = shootspit;
    this.targetRPM = velocity;
    this.feedForward = new SimpleMotorFeedforward(Constants.ShooterConstants.SHOOTSPIT_KS, Constants.ShooterConstants.SHOOTSPIT_KV, Constants.ShooterConstants.SHOOTSPIT_KA);
    addRequirements(SHOOTSPIT);
  }

 
  @Override
  public void initialize() {}

  
  @Override
  public void execute() {
    SHOOTSPIT.setVelocityWithFeedforward(targetRPM, feedForward);

  }

  @Override
  public void end(boolean interrupted) {
    SHOOTSPIT.stop();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
