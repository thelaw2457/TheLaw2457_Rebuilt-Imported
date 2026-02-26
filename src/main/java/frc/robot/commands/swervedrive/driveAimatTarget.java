package frc.robot.commands.swervedrive;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotContainer;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;

public class driveAimatTarget extends Command {
  private  SwerveSubsystem SwerveSub;
  private DoubleSupplier translationX;
  private DoubleSupplier translationY;
  private double heading;
  private double lastGoodHeading;
  private PIDController aimPID;
  private double filteredOmega = 0;
  /** Creates a new driveAimAtTarget. */
  public driveAimatTarget(SwerveSubsystem s_SwerveSubsystem, DoubleSupplier translationX, DoubleSupplier translationY) {
    this.SwerveSub = s_SwerveSubsystem;
    this.translationX = translationX;
    this.translationY = translationY;
    lastGoodHeading = 0;
    aimPID = new PIDController(0.025, 0.0, 0.004);
    aimPID.setTolerance(0.5); // degrees
    // Use addRequirements() here to declare subsystem dependencies.
    addRequirements(s_SwerveSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    //SwerveSub.setVisionTargetID(10);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
//     if(SwerveSub.isValidVisionTarget()){
//       //heading = Math.pow(-SwerveSub.getVisionAngle()/30,3);
//       heading = -SwerveSub.getVisionAngle()/50;
//     }else{
//       System.out.println("Warning: Swerve Aim: Lost Target!");
//       heading = 0;
//     }
//     lastGoodHeading = heading;

//     //System.out.println("Target is: " + heading);
//     //SwerveSub.driveCommand(translationX, translationY, heading);


//     SwerveSub.getSwerveDrive().drive(new Translation2d(Math.pow(translationX.getAsDouble(), 3) * SwerveSub.getSwerveDrive().getMaximumChassisVelocity(),
//     Math.pow(translationY.getAsDouble(), 3) * SwerveSub.getSwerveDrive().getMaximumChassisVelocity()),
//     heading * SwerveSub.getSwerveDrive().getMaximumChassisAngularVelocity(),
// true,
// false);

    double xSpeed = Math.pow(translationX.getAsDouble(), 3) *
            SwerveSub.getSwerveDrive().getMaximumChassisVelocity();

    double ySpeed = Math.pow(translationY.getAsDouble(), 3) *
            SwerveSub.getSwerveDrive().getMaximumChassisVelocity();

    double omega = 0;

    if (SwerveSub.isValidVisionTarget()) {

        double visionError = SwerveSub.getVisionAngle();

        if (Math.abs(visionError) < 0.5) {
            omega = 0;
        } else {
            omega = MathUtil.clamp(
                aimPID.calculate(visionError, 0),
                -0.6,
                0.6
            );
        }

    } else {
        aimPID.reset();
        omega = 0;
    }

    filteredOmega = filteredOmega * 0.7 + omega * 0.3;

    SwerveSub.getSwerveDrive().driveFieldOriented(
        ChassisSpeeds.fromFieldRelativeSpeeds(
            xSpeed,
            ySpeed,
            filteredOmega *
            SwerveSub.getSwerveDrive().getMaximumChassisAngularVelocity() *
            0.4,
            SwerveSub.getHeading()
        )
    );

  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    //System.out.println("Warning: Swerve Aim: Target Lost!");
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    //return !SwerveSub.isValidVisionTarget();
    return false;
  }
}