// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Configs;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.studica.frc.AHRS;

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
import edu.wpi.first.wpilibj2.command.RunCommand;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import frc.robot.Constants;
import frc.robot.Constants.AgitatorConstants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.Constants.PivotConstants;
import frc.robot.commands.AgitatorSpin;
import frc.robot.commands.IntakeSlurp;
import frc.robot.commands.KickerKick;
import frc.robot.commands.PivotPos;
import frc.robot.commands.ShooterSpit;
import frc.robot.commands.ShooterSpit2;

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
 * This class is where the bulk of the robot should be declared.
 */
public class RobotContainer
{
  final AgitatorSubsystem m_agitator = new AgitatorSubsystem();
  final ShooterSubsystem m_shooter = new ShooterSubsystem();
  final IntakeSubsystem m_intake = new IntakeSubsystem();

  final IntakePivotSubsystem m_pivot = new IntakePivotSubsystem();

  final ShooterSubsystem2 m_shooter2 = new ShooterSubsystem2();

  final KickerSubsystem m_kicker = new KickerSubsystem();

  final ClimbSubsystem m_climb = new ClimbSubsystem();


  // ============================================================
  // DRIVER CONTROLLERS
  // ============================================================

  final CommandXboxController driverXbox = new CommandXboxController(0);
  final CommandXboxController secondXbox = new CommandXboxController(1);


  // ============================================================
  // STUDICA NAVX2
  //
  // Used ONLY for TELEOP field-oriented driving.
  //
  // PathPlanner autonomous continues using YAGSL's
  // internal odometry/heading.
  // ============================================================

  private final AHRS navX2 =
      new AHRS(AHRS.NavXComType.kMXP_SPI);


  /**
   * Zero the NavX2 so the robot's current direction becomes
   * the field-oriented forward direction.
   */
  public void zeroNavX2()
  {
    navX2.zeroYaw();
  }


  // ============================================================
  // SWERVE SUBSYSTEM
  // ============================================================

  private final SwerveSubsystem drivebase =
      new SwerveSubsystem(
          new File(
              Filesystem.getDeployDirectory(),
              "swerve/neo"));


  // ============================================================
  // PATHPLANNER AUTO CHOOSER
  // ============================================================

  private final SendableChooser<Command> autoChooser;


  /**
   * Original YAGSL SwerveInputStream.
   * Kept here so the rest of the project remains the same.
   */
  SwerveInputStream driveAngularVelocity =
      SwerveInputStream.of(
              drivebase.getSwerveDrive(),
              () -> driverXbox.getLeftY(),
              () -> driverXbox.getLeftX())
          .withControllerRotationAxis(driverXbox::getRightX)
          .deadband(OperatorConstants.DEADBAND)
          .scaleTranslation(0.8)
          .allianceRelativeControl(true);


  /**
   * Direct-angle driving.
   */
  SwerveInputStream driveDirectAngle =
      driveAngularVelocity.copy()
          .withControllerHeadingAxis(
              driverXbox::getRightX,
              driverXbox::getRightY)
          .headingWhile(true);


  /**
   * Robot-oriented driving.
   */
  SwerveInputStream driveRobotOriented =
      driveAngularVelocity.copy()
          .robotRelative(false)
          .allianceRelativeControl(true);


  /**
   * Keyboard/controller alternative.
   */
  SwerveInputStream driveAngularVelocityKeyboard =
      SwerveInputStream.of(
              drivebase.getSwerveDrive(),
              () -> -driverXbox.getLeftY(),
              () -> -driverXbox.getLeftX())
          .withControllerRotationAxis(
              () -> driverXbox.getRawAxis(2))
          .deadband(OperatorConstants.DEADBAND)
          .scaleTranslation(0.8)
          .allianceRelativeControl(true);


  /**
   * Keyboard/controller direct-angle driving.
   */
  SwerveInputStream driveDirectAngleKeyboard =
      driveAngularVelocityKeyboard.copy()
          .withControllerHeadingAxis(
              () ->
                  Math.sin(
                      driverXbox.getRawAxis(2) * Math.PI)
                      * (Math.PI * 2),

              () ->
                  Math.cos(
                      driverXbox.getRawAxis(2) * Math.PI)
                      * (Math.PI * 2))
          .headingWhile(true)
          .translationHeadingOffset(true)
          .translationHeadingOffset(
              Rotation2d.fromDegrees(0));


  /**
   * Get the heading from the Studica NavX2.
   *
   * This is used ONLY by teleop field-oriented driving.
   *
   * YAGSL's getHeading() is intentionally left alone so
   * PathPlanner autonomous continues using YAGSL odometry.
   */
  private Rotation2d getNavX2Heading()
  {
    return Rotation2d.fromDegrees(-navX2.getYaw());
  }


  // ============================================================
  // CONSTRUCTOR
  // ============================================================

  public RobotContainer()
  {
    configureBindings();

    DriverStation.silenceJoystickConnectionWarning(true);


    // ============================================================
    // PATHPLANNER NAMED COMMANDS
    // ============================================================

    NamedCommands.registerCommand(
        "Intake pivot",
        new PivotPos(
            m_pivot,
            Constants.PivotConstants.PIVOT_INTAKE_POS).withTimeout(1));

             NamedCommands.registerCommand(
        "Intake pivot up",
        new PivotPos(
            m_pivot,
            Constants.PivotConstants.PIVOT_STOW_POS).withTimeout(1));

  NamedCommands.registerCommand(
    "intake 1710",
    new IntakeSlurp(
        m_intake,
        Constants.IntakeConstants.INTAKE_SLURP
    ).withTimeout(3.0)
);


    NamedCommands.registerCommand(
    "Intake slurp for fuel",
    new IntakeSlurp(
        m_intake,
        Constants.IntakeConstants.INTAKE_SLURP
    ).withTimeout(5.0)
);
    NamedCommands.registerCommand(
    "shoot trench",
    new ShooterSpit(
        m_shooter,
        Constants.ShooterConstants.SHOOTSPIT_HUB
    ).withTimeout(5.0)
);

  NamedCommands.registerCommand(
    "shoot2 trench",
    new ShooterSpit2(
        m_shooter2,
        Constants.Shooter2Constants.SHOOTSPIT_HUB
    ).withTimeout(5.0)
);

 NamedCommands.registerCommand(
    "shoot tower",
    new ShooterSpit(
        m_shooter,
        Constants.ShooterConstants.SHOOTSPIT_HUB
    ).withTimeout(10.0)
);

  NamedCommands.registerCommand(
    "shoot2 tower",
    new ShooterSpit2(
        m_shooter2,
        Constants.Shooter2Constants.SHOOTSPIT_HUB
    ).withTimeout(10.0)
);
  NamedCommands.registerCommand(
    "Kicker kick",
    new KickerKick(
        m_kicker,
        Constants.KickerConstants.KICKERKICK
    ).withTimeout(9.0)
);
 NamedCommands.registerCommand(
    "Kicker kick",
    new KickerKick(
        m_kicker,
        Constants.KickerConstants.KICKERKICK
    ).withTimeout(9.0)
);
 NamedCommands.registerCommand(
    "Agitator",
    new AgitatorSpin(
        m_agitator,
        Constants.AgitatorConstants.AGITATOR_SPIN
    ).withTimeout(9.0)
);




    NamedCommands.registerCommand(
        "test",
        Commands.print("I EXIST"));


    // ============================================================
    // PATHPLANNER AUTO CHOOSER
    // ============================================================

    autoChooser = AutoBuilder.buildAutoChooser();


    autoChooser.setDefaultOption(
        "Do Nothing",
        Commands.none());


    autoChooser.addOption(
        "Drive Forward",
        drivebase.driveForward().withTimeout(1));


    SmartDashboard.putData(
        "Auto Chooser",
        autoChooser);

        
  }


  // ============================================================
  // CONTROLLER BINDINGS
  // ============================================================

  private void configureBindings()
  {
    /*
     * These are kept from your original code.
     */

    Command driveFieldOrientedDirectAngle =
        drivebase.driveFieldOriented(driveDirectAngle);


    Command driveFieldOrientedAnglularVelocity =
        drivebase.driveFieldOriented(driveAngularVelocity);


    Command driveRobotOrientedAngularVelocity =
        drivebase.driveFieldOriented(driveRobotOriented);


    Command driveSetpointGen =
        drivebase.driveWithSetpointGeneratorFieldRelative(
            driveDirectAngle);


    Command driveFieldOrientedDirectAngleKeyboard =
        drivebase.driveFieldOriented(
            driveDirectAngleKeyboard);


    Command driveFieldOrientedAnglularVelocityKeyboard =
        drivebase.driveFieldOriented(
            driveAngularVelocityKeyboard);


    Command driveSetpointGenKeyboard =
        drivebase.driveWithSetpointGeneratorFieldRelative(
            driveDirectAngleKeyboard);


    // ============================================================
    // SIMULATION CONTROLS
    // ============================================================

    if (RobotBase.isSimulation())
    {
      drivebase.setDefaultCommand(
          driveFieldOrientedDirectAngleKeyboard);
    }


    // ============================================================
    // SIMULATION TESTING
    // ============================================================

    if (Robot.isSimulation())
    {
      Pose2d target =
          new Pose2d(
              new Translation2d(1, 4),
              Rotation2d.fromDegrees(90));


      driveDirectAngleKeyboard.driveToPose(
          () -> target,

          new ProfiledPIDController(
              5,
              0,
              0,
              new Constraints(
                  5,
                  2)),

          new ProfiledPIDController(
              5,
              0,
              0,
              new Constraints(
                  Units.degreesToRadians(360),
                  Units.degreesToRadians(180))));


      driverXbox.start().onTrue(
          Commands.runOnce(
              () ->
                  drivebase.resetOdometry(
                      new Pose2d(
                          3,
                          3,
                          new Rotation2d()))));


      driverXbox.button(1).whileTrue(
          drivebase.sysIdDriveMotorCommand());


      driverXbox.button(2).whileTrue(
          Commands.runEnd(
              () ->
                  driveDirectAngleKeyboard
                      .driveToPoseEnabled(true),

              () ->
                  driveDirectAngleKeyboard
                      .driveToPoseEnabled(false)));
    }


    // ============================================================
    // TEST MODE
    // ============================================================

    if (DriverStation.isTest())
    {
      drivebase.setDefaultCommand(
          driveFieldOrientedAnglularVelocity);


      driverXbox.x().whileTrue(
          Commands.runOnce(
              drivebase::lock,
              drivebase).repeatedly());


      // Zero NavX2 in test mode.
      driverXbox.start().onTrue(
          Commands.runOnce(
              this::zeroNavX2));


      driverXbox.back().whileTrue(
          drivebase.centerModulesCommand());


      driverXbox.leftBumper().onTrue(
          Commands.none());


      driverXbox.rightBumper().onTrue(
          Commands.none());
    }


    // ============================================================
    // NORMAL DRIVER CONTROLS
    // ============================================================

    else
    {
      // ==========================================================
      // ZERO NAVX2
      //
      // Press A to make the current robot direction the
      // zero/forward direction for teleop field-oriented drive.
      // ==========================================================

      driverXbox.a().onTrue(
          Commands.runOnce(
              this::zeroNavX2));


      // ==========================================================
      // AGITATOR
      // ==========================================================

      driverXbox.start().whileTrue(
          new AgitatorSpin(
              m_agitator,
              Constants.AgitatorConstants.AGITATOR_SPIN));


      // ==========================================================
      // KICKER
      // ==========================================================

      driverXbox.start().whileTrue(
          new KickerKick(
              m_kicker,
              Constants.KickerConstants.KICKERKICK));


      // ==========================================================
      // SHOOTER - FAR
      // ==========================================================

      driverXbox.rightTrigger().whileTrue(
          new ShooterSpit(
              m_shooter,
              Constants.ShooterConstants.SHOOTSPIT_FAR));


      driverXbox.rightTrigger().whileTrue(
          new ShooterSpit2(
              m_shooter2,
              Constants.Shooter2Constants.SHOOTSPIT_FAR));


      // ==========================================================
      // SHOOTER - HUB
      // ==========================================================

      driverXbox.rightBumper().whileTrue(
          new ShooterSpit(
              m_shooter,
              Constants.ShooterConstants.SHOOTSPIT_HUB));


      driverXbox.rightBumper().whileTrue(
          new ShooterSpit2(
              m_shooter2,
              Constants.Shooter2Constants.SHOOTSPIT_HUB));


      // ==========================================================
      // SHOOTER - MID
      // ==========================================================

      driverXbox.leftBumper().whileTrue(
          new ShooterSpit(
              m_shooter,
              Constants.ShooterConstants.SHOOTSPIT_MID));


      driverXbox.leftBumper().whileTrue(
          new ShooterSpit2(
              m_shooter2,
              Constants.Shooter2Constants.SHOOTSPIT_MID));


      // ==========================================================
      // SHOOTER - TRENCH
      // ==========================================================

      driverXbox.leftTrigger().whileTrue(
          new ShooterSpit(
              m_shooter,
              Constants.ShooterConstants.SHOOTSPIT_TRENCH));


      driverXbox.leftTrigger().whileTrue(
          new ShooterSpit2(
              m_shooter2,
              Constants.Shooter2Constants.SHOOTSPIT_TRENCH));


      // ==========================================================
      // SECOND CONTROLLER
      // ==========================================================

      secondXbox.b().whileTrue(
          new IntakeSlurp(
              m_intake,
              Constants.IntakeConstants.INTAKE_AUTO_SLURP));

              secondXbox.x().whileTrue(
          new IntakeSlurp(
              m_intake,
              Constants.IntakeConstants.INTAKE_PUKE));


      secondXbox.leftBumper().onTrue(
          new PivotPos(
              m_pivot,
              Constants.PivotConstants.PIVOT_STOW_POS));


      secondXbox.rightBumper().onTrue(
          new PivotPos(
              m_pivot,
              Constants.PivotConstants.PIVOT_INTAKE_POS));
              secondXbox.y().onTrue(
          new PivotPos(
              m_pivot,
              Constants.PivotConstants.PIVOT_STARTING_POS));
    }


    // ============================================================
    // NAVX2 FIELD-ORIENTED SWERVE DRIVE
    // ============================================================
    //
    // IMPORTANT:
    //
    // The Xbox joystick represents FIELD-relative movement.
    //
    // NavX2 supplies the robot's current heading.
    //
    // fromFieldRelativeSpeeds() converts the desired field
    // movement into ROBOT-relative ChassisSpeeds.
    //
    // Because the result is already robot-relative, we MUST
    // send it using setChassisSpeeds().
    //
    // DO NOT use driveFieldOriented() here because that would
    // perform another field-relative conversion using YAGSL's
    // internal heading.
    //
    // PathPlanner autonomous is NOT changed by this.
    // ============================================================

    drivebase.setDefaultCommand(
        new RunCommand(
            () -> {

              // --------------------------------------------------
              // FORWARD / BACKWARD
              // --------------------------------------------------

              double xSpeed =
                  -driverXbox.getLeftY()
                      * drivebase
                          .getSwerveDrive()
                          .getMaximumChassisVelocity();


              // --------------------------------------------------
              // LEFT / RIGHT
              // --------------------------------------------------

              double ySpeed =
                  -driverXbox.getLeftX()
                      * drivebase
                          .getSwerveDrive()
                          .getMaximumChassisVelocity();


              // --------------------------------------------------
              // ROTATION
              // --------------------------------------------------

              double omega =
                  -driverXbox.getRightX()
                      * drivebase
                          .getSwerveDrive()
                          .getMaximumChassisAngularVelocity()
                      * 0.8;


              // --------------------------------------------------
              // CONVERT FIELD-RELATIVE TO ROBOT-RELATIVE
              // USING STUDICA NAVX2
              // --------------------------------------------------

              ChassisSpeeds robotRelativeSpeeds =
                  ChassisSpeeds.fromFieldRelativeSpeeds(
                      xSpeed,
                      ySpeed,
                      omega,
                      getNavX2Heading());


              // --------------------------------------------------
              // SEND ROBOT-RELATIVE SPEEDS DIRECTLY TO YAGSL
              //
              // DO NOT use driveFieldOriented() here.
              // --------------------------------------------------

              drivebase
                  .getSwerveDrive()
                  .setChassisSpeeds(
                      robotRelativeSpeeds);

            },
            drivebase));
  }


  // ============================================================
  // PATHPLANNER AUTONOMOUS
  // ============================================================

  /**
   * Return the selected PathPlanner autonomous command.
   */
  public Command getAutonomousCommand()
  {
    return autoChooser.getSelected();
  }


  // ============================================================
  // MOTOR BRAKE / COAST
  // ============================================================

  /**
   * Set the swerve motor brake/coast mode.
   */
  public void setMotorBrake(boolean brake)
  {
    drivebase.setMotorBrake(brake);
  }
}