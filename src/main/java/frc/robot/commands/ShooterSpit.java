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


public class ShooterSpit extends Command {

private ShooterSubsystem SHOOTSPIT;
private SimpleMotorFeedforward feedForward;
 
  public ShooterSpit(ShooterSubsystem shootspit,double setpoint) {

    this.SHOOTSPIT = shootspit;
    this.feedForward = new SimpleMotorFeedforward(0, 0, 0);
    addRequirements(SHOOTSPIT);
  }

 
  @Override
  public void initialize() {}

  
  @Override
  public void execute() {
    feedForward.calculate(0);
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
