// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.AgitatorSubsystem;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class AgitatorSpin2 extends Command {
  /** Creates a new AgitatorSpin. */

 private AgitatorSubsystem AGITATOR2;
 private double agitatorspeed;


  public AgitatorSpin2(AgitatorSubsystem agitator, double speed) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.AGITATOR2 = agitator;
    this.agitatorspeed = speed;
    addRequirements(AGITATOR2);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    AGITATOR2.set(agitatorspeed);
    
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    AGITATOR2.stop();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
