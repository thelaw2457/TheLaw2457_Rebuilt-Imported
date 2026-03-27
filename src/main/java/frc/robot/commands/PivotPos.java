// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.IntakePivotSubsystem;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class PivotPos extends Command {

  private IntakePivotSubsystem PIVOT;
  private PIDController pidController;
  /** Creates a new PivotPos. */
  public PivotPos(IntakePivotSubsystem pivot, double setpoint) {
    // Use addRequirements() here to declare subsystem dependencies.

    this.PIVOT = pivot;
    this.pidController = new PIDController(Constants.PivotConstants.PIVOT_KP, Constants.PivotConstants.PIVOT_KI, Constants.PivotConstants.PIVOT_KD);
    pidController.setSetpoint(setpoint);
    addRequirements(PIVOT);

  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {

    double speed = pidController.calculate(PIVOT.getPosition());
    PIVOT.set(speed);

  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    PIVOT.stop();
}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
