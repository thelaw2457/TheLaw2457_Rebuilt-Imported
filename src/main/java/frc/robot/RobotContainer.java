// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.AgitatorSpin;
import frc.robot.commands.ClimbDown;
import frc.robot.commands.ClimbLift;
import frc.robot.commands.ClimbStart;
import frc.robot.commands.IntakeSlurp;
import frc.robot.commands.KickerKick;
import frc.robot.commands.PivotPos;
//import frc.robot.commands.PivotPosition;
import frc.robot.commands.ShooterSpit;
import frc.robot.commands.ShooterSpit2;
import frc.robot.commands.swervedrive.driveAimatTarget;
import frc.robot.subsystems.AgitatorSubsystem;
import frc.robot.subsystems.ClimbSubsystem;
import frc.robot.subsystems.IntakePivotSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.KickerSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.ShooterSubsystem2;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import java.io.File;
import swervelib.SwerveInputStream;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a "declarative" paradigm, very
 * little robot logic should actually be handled in the {@link Robot} periodic methods (other than the scheduler calls).
 * Instead, the structure of the robot (including subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer
{

  // Replace with CommandPS4Controller or CommandJoystick if needed
  final         CommandXboxController driverXbox = new CommandXboxController(0);
  final CommandXboxController secondXbox = new CommandXboxController(1);
  // The robot's subsystems and commands are defined here...
  final SwerveSubsystem       drivebase  = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(),
                                                                                "swerve/neo"));

  final IntakeSubsystem m_intake = new IntakeSubsystem();

  final IntakePivotSubsystem m_pivot = new IntakePivotSubsystem();

  final ShooterSubsystem m_shooter = new ShooterSubsystem();
  final ShooterSubsystem2 m_shooter2 = new ShooterSubsystem2();

  final KickerSubsystem m_kicker = new KickerSubsystem();

  final ClimbSubsystem m_climb = new ClimbSubsystem();

  final AgitatorSubsystem m_agitator = new AgitatorSubsystem();


  private final SendableChooser<Command> autoChooser;

  /**
   * Converts driver input into a field-relative ChassisSpeeds that is controlled by angular velocity.
   */
  SwerveInputStream driveAngularVelocity = SwerveInputStream.of(drivebase.getSwerveDrive(),
                                                                () -> driverXbox.getLeftY() * -1,
                                                                () -> driverXbox.getLeftX() * -1)
                                                            .withControllerRotationAxis(() -> -driverXbox.getRightX())
                                                            .deadband(OperatorConstants.DEADBAND)
                                                            .scaleTranslation(0.8)
                                                            .allianceRelativeControl(true)
                                                            .robotRelative(false);

  /**
   * Clone's the angular velocity input stream and converts it to a fieldRelative input stream.
   */
  SwerveInputStream driveDirectAngle = driveAngularVelocity.copy().withControllerHeadingAxis(driverXbox::getRightX,
                                                                                             driverXbox::getRightY)
                                                           .headingWhile(true);

  /**
   * Clone's the angular velocity input stream and converts it to a robotRelative input stream.
   */
  SwerveInputStream driveRobotOriented = driveAngularVelocity.copy().robotRelative(true)
                                                             .allianceRelativeControl(false);

  SwerveInputStream driveAngularVelocityKeyboard = SwerveInputStream.of(drivebase.getSwerveDrive(),
                                                                        () -> -driverXbox.getLeftY(),
                                                                        () -> -driverXbox.getLeftX())
                                                                    .withControllerRotationAxis(() -> driverXbox.getRawAxis(
                                                                        2))
                                                                    .deadband(OperatorConstants.DEADBAND)
                                                                    .scaleTranslation(0.8)
                                                                    .allianceRelativeControl(true);
  // Derive the heading axis with math!
  SwerveInputStream driveDirectAngleKeyboard     = driveAngularVelocityKeyboard.copy()
                                                                               .withControllerHeadingAxis(() ->
                                                                                                              Math.sin(
                                                                                                                  driverXbox.getRawAxis(
                                                                                                                      2) *
                                                                                                                  Math.PI) *
                                                                                                              (Math.PI *
                                                                                                               2),
                                                                                                          () ->
                                                                                                              Math.cos(
                                                                                                                  driverXbox.getRawAxis(
                                                                                                                      2) *
                                                                                                                  Math.PI) *
                                                                                                              (Math.PI *
                                                                                                               2))
                                                                               .headingWhile(true)
                                                                               .translationHeadingOffset(true)
                                                                               .translationHeadingOffset(Rotation2d.fromDegrees(
                                                                                   0));

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer()
  {
    // Configure the trigger bindings
    configureBindings();
    configureButtonBindings();
    configureNamedAutoCommands();
    DriverStation.silenceJoystickConnectionWarning(true);
    
    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Auto Mode", autoChooser);

    NamedCommands.registerCommand("test", Commands.print("I EXIST"));
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary predicate, or via the
   * named factories in {@link edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for
   * {@link CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller PS4}
   * controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight joysticks}.
   */

  private void configureNamedAutoCommands() {

    NamedCommands.registerCommand("Shooter Start", new ShooterSpit(m_shooter, Constants.ShooterConstants.SHOOTSPIT_MID));
    NamedCommands.registerCommand("Kicker Start", new InstantCommand(() -> m_kicker.set(Constants.KickerConstants.KICKERKICK)).andThen(new WaitCommand(4)).andThen(new InstantCommand(() -> m_kicker.set(0))));
    NamedCommands.registerCommand("Hub Start", new ShooterSpit2(m_shooter2, Constants.Shooter2Constants.SHOOTSPIT_TRENCH));
    NamedCommands.registerCommand("Bump Shot Top", new ShooterSpit(m_shooter, Constants.ShooterConstants.SHOOTSPIT_MID));
    NamedCommands.registerCommand("Bump Shot Bottom", new ShooterSpit2(m_shooter2, Constants.Shooter2Constants.SHOOTSPIT_MID));
    NamedCommands.registerCommand("Kicker No Wait", new KickerKick(m_kicker, Constants.KickerConstants.KICKERKICK));
    NamedCommands.registerCommand("Far Shooter", new InstantCommand(() -> m_shooter.setVelocity(Constants.ShooterConstants.SHOOTSPIT_FAR)).alongWith(new InstantCommand(() -> m_shooter2.setVelocity(Constants.ShooterConstants.SHOOTSPIT_FAR))));
  }

  private void configureBindings() 
  {
    Command driveFieldOrientedDirectAngle      = drivebase.driveFieldOriented(driveDirectAngle);
    Command driveFieldOrientedAnglularVelocity = drivebase.driveFieldOriented(driveAngularVelocity);
    Command driveRobotOrientedAngularVelocity  = drivebase.driveFieldOriented(driveRobotOriented);
    Command driveSetpointGen = drivebase.driveWithSetpointGeneratorFieldRelative(
        driveDirectAngle);
    Command driveFieldOrientedDirectAngleKeyboard      = drivebase.driveFieldOriented(driveDirectAngleKeyboard);
    Command driveFieldOrientedAnglularVelocityKeyboard = drivebase.driveFieldOriented(driveAngularVelocityKeyboard);
    Command driveSetpointGenKeyboard = drivebase.driveWithSetpointGeneratorFieldRelative(
        driveDirectAngleKeyboard);

    drivebase.setDefaultCommand(
    new RunCommand(() -> {

        double xSpeed = driverXbox.getLeftY() *
                drivebase.getSwerveDrive().getMaximumChassisVelocity();

        double ySpeed = driverXbox.getLeftX() *
                drivebase.getSwerveDrive().getMaximumChassisVelocity();

        double omega = driverXbox.getRightX() *
                drivebase.getSwerveDrive().getMaximumChassisAngularVelocity() * 0.8;

        drivebase.getSwerveDrive().driveFieldOriented(
            ChassisSpeeds.fromFieldRelativeSpeeds(
                xSpeed,
                ySpeed,
                omega,
                drivebase.getHeading().unaryMinus()
            )
        );

    }, drivebase)
);


    if (Robot.isSimulation())
    {
      Pose2d target = new Pose2d(new Translation2d(1, 4),
                                 Rotation2d.fromDegrees(90));
      //drivebase.getSwerveDrive().field.getObject("targetPose").setPose(target);
      driveDirectAngleKeyboard.driveToPose(() -> target,
                                           new ProfiledPIDController(5,
                                                                     0,
                                                                     0,
                                                                     new Constraints(5, 2)),
                                           new ProfiledPIDController(5,
                                                                     0,
                                                                     0,
                                                                     new Constraints(Units.degreesToRadians(360),
                                                                                     Units.degreesToRadians(180))
                                           ));
      driverXbox.start().onTrue(Commands.runOnce(() -> drivebase.resetOdometry(new Pose2d(3, 3, new Rotation2d()))));
      driverXbox.button(1).whileTrue(drivebase.sysIdDriveMotorCommand());
      driverXbox.button(2).whileTrue(Commands.runEnd(() -> driveDirectAngleKeyboard.driveToPoseEnabled(true),
                                                     () -> driveDirectAngleKeyboard.driveToPoseEnabled(false)));

//      driverXbox.b().whileTrue(
//          drivebase.driveToPose(
//              new Pose2d(new Translation2d(4, 4), Rotation2d.fromDegrees(0)))
//                              );

    }
    if (DriverStation.isTest())
    {
      drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity); // Overrides drive command above!

      driverXbox.x().whileTrue(Commands.runOnce(drivebase::lock, drivebase).repeatedly());
      driverXbox.y().whileTrue(drivebase.driveToDistanceCommand(1.0, 0.2));
      driverXbox.start().onTrue((Commands.runOnce(drivebase::zeroGyro)));
      driverXbox.back().whileTrue(drivebase.centerModulesCommand());
      // driverXbox.leftBumper().onTrue(Commands.none());
      driverXbox.rightBumper().onTrue(Commands.none());
    } else
    {
      // driverXbox.a().onTrue((Commands.runOnce(drivebase::zeroGyro)));
      // driverXbox.x().onTrue(Commands.runOnce(drivebase::addFakeVisionReading));
      // driverXbox.start().whileTrue(Commands.none());
      // driverXbox.back().whileTrue(Commands.none());
      // // driverXbox.leftBumper().whileTrue(Commands.runOnce(drivebase::lock, drivebase).repeatedly());
      // driverXbox.rightBumper().onTrue(Commands.none());
    }

    // driverXbox.leftBumper().whileTrue(new driveAimatTarget(drivebase, ()->MathUtil.applyDeadband(-driverXbox.getLeftY(), OperatorConstants.LEFT_Y_DEADBAND), ()->MathUtil.applyDeadband(-driverXbox.getLeftX(), OperatorConstants.DEADBAND)));

  }

  private void configureButtonBindings() {
    driverXbox.a().onTrue((Commands.runOnce(drivebase::zeroGyro)));

    // new Trigger(driverXbox.leftBumper())
    // .whileTrue(new RunCommand(
    //   () -> drivebase.drive(
    //     new Translation2d(
    //       -driverXbox.getLeftY(),
    //       -driverXbox.getLeftX()),
    //       LimelightHelpers.getTX("thelaw") * -0.04,
    //       false
    //     ),
    //   drivebase 
    // ));

    driverXbox.y().whileTrue(new driveAimatTarget(drivebase, ()->MathUtil.applyDeadband(driverXbox.getLeftY(), OperatorConstants.LEFT_Y_DEADBAND), ()->MathUtil.applyDeadband(driverXbox.getLeftX(), OperatorConstants.DEADBAND)));

    secondXbox.b().whileTrue(new IntakeSlurp(m_intake, Constants.IntakeConstants.INTAKE_SLURP));
    secondXbox.leftBumper().onTrue(new PivotPos(m_pivot, Constants.PivotConstants.PIVOT_STARTING_POS));
    secondXbox.rightBumper().onTrue(new PivotPos(m_pivot, Constants.PivotConstants.PIVOT_INTAKE_POS));

    driverXbox.rightTrigger().whileTrue(new ShooterSpit(m_shooter, Constants.ShooterConstants.SHOOTSPIT_FAR));
    driverXbox.rightTrigger().whileTrue(new ShooterSpit2(m_shooter2, Constants.Shooter2Constants.SHOOTSPIT_FAR));                                                         
    driverXbox.leftBumper().whileTrue(new ShooterSpit(m_shooter, Constants.ShooterConstants.SHOOTSPIT_MID));
    driverXbox.leftBumper().whileTrue(new ShooterSpit2(m_shooter2, Constants.Shooter2Constants.SHOOTSPIT_MID));
      driverXbox.rightBumper().whileTrue(new ShooterSpit(m_shooter, Constants.ShooterConstants.SHOOTSPIT_HUB));
    driverXbox.rightBumper().whileTrue(new ShooterSpit2(m_shooter2, Constants.Shooter2Constants.SHOOTSPIT_HUB));
    driverXbox.leftTrigger().whileTrue(new ShooterSpit(m_shooter, Constants.ShooterConstants.SHOOTSPIT_DEPOT));
    driverXbox.leftTrigger().whileTrue(new ShooterSpit2(m_shooter2, Constants.Shooter2Constants.SHOOTSPIT_DEPOT)); 

   

    secondXbox.a().whileTrue(new ClimbStart(m_climb, Constants.ClimbConstants.CLIMB_POS));
    secondXbox.x().whileTrue(new ClimbLift(m_climb, Constants.ClimbConstants.CLIMB_UP));
    secondXbox.y().whileTrue(new ClimbDown(m_climb, Constants.ClimbConstants.CLIMB_DOWN));

    driverXbox.start().whileTrue(new KickerKick(m_kicker, Constants.KickerConstants.KICKERKICK));
    driverXbox.start().whileTrue(new AgitatorSpin(m_agitator, Constants.AgitatorConstants.AGITATOR_SPIN));
  

    // driverXbox.start().onTrue(new PivotPos(m_pivot, 0.2)); //TODO: replace with constants
    // driverXbox.back().onTrue(new PivotPos(m_pivot, 0)); //TODO: replace with constants

    ChassisSpeeds speeds = drivebase.getSwerveDrive().getRobotVelocity();
    double vx = speeds.vxMetersPerSecond;
    double vy = speeds.vyMetersPerSecond;
    double omega = speeds.omegaRadiansPerSecond;
    double speed = Math.hypot(vx, vy);
    SmartDashboard.putNumber("Robot Speed", speed);


  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand()
  {
    // An example command will be run in autonomous
    return autoChooser.getSelected();
    
  }

  public void setMotorBrake(boolean brake)
  {
    drivebase.setMotorBrake(brake);
  }

  
}
