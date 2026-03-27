// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
//

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ClimbSubsystem;


public class ClimbStart extends Command {

  private ClimbSubsystem CLIMB;
  private double climbspeed;
  
  public ClimbStart(ClimbSubsystem climb, double speed) {

    this.CLIMB = climb;
    this.climbspeed = speed;
    addRequirements(CLIMB);
   
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {

   if (CLIMB.getPosition() <= 4.05) { //TODO: replace with actual minimum
        CLIMB.set(0);
   } else
        CLIMB.set(climbspeed);
  }
  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    CLIMB.stop();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
