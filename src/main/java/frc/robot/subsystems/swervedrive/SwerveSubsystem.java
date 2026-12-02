// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.swervedrive;

import static edu.wpi.first.units.Units.Meter;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.util.Units;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Config;

import frc.robot.Constants;

import java.io.File;
import java.io.IOException;
import java.util.Arrays;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.json.simple.parser.ParseException;

import swervelib.SwerveController;
import swervelib.SwerveDrive;
import swervelib.SwerveDriveTest;
import swervelib.math.SwerveMath;
import swervelib.parser.SwerveControllerConfiguration;
import swervelib.parser.SwerveDriveConfiguration;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

public class SwerveSubsystem extends SubsystemBase
{
  /**
   * Swerve drive object.
   */
  private final SwerveDrive swerveDrive;

  /**
   * Initialize SwerveDrive with the directory provided.
   *
   * @param directory Directory of swerve drive config files.
   */
  public SwerveSubsystem(File directory)
  {
    boolean blueAlliance =
        DriverStation.getAlliance().isPresent()
            && DriverStation.getAlliance().get() == Alliance.Blue;

    Pose2d startingPose =
        blueAlliance
            ? new Pose2d(
                new Translation2d(
                    Meter.of(1),
                    Meter.of(4)),
                Rotation2d.fromDegrees(0))
            : new Pose2d(
                new Translation2d(
                    Meter.of(16),
                    Meter.of(4)),
                Rotation2d.fromDegrees(180));

    // Configure the Telemetry before creating the SwerveDrive
    // to avoid unnecessary objects being created.
    SwerveDriveTelemetry.verbosity =
        TelemetryVerbosity.HIGH;

    try
    {
      swerveDrive =
          new SwerveParser(directory)
              .createSwerveDrive(
                  Constants.MAX_SPEED,
                  startingPose);

      // Alternative method if you don't want to supply
      // the conversion factor via JSON files.
      // swerveDrive = new SwerveParser(directory)
      //     .createSwerveDrive(
      //         maximumSpeed,
      //         angleConversionFactor,
      //         driveConversionFactor);
    }
    catch (Exception e)
    {
      throw new RuntimeException(e);
    }

    swerveDrive.setHeadingCorrection(false);

    swerveDrive.setCosineCompensator(false);

    swerveDrive.setAngularVelocityCompensation(
        true,
        true,
        0.1);

    swerveDrive.setModuleEncoderAutoSynchronize(
        false,
        1);

    // swerveDrive.pushOffsetsToEncoders();

    setupPathPlanner();
  }

  /**
   * Construct the swerve drive.
   *
   * @param driveCfg SwerveDriveConfiguration for the swerve.
   * @param controllerCfg SwerveController.
   */
  public SwerveSubsystem(
      SwerveDriveConfiguration driveCfg,
      SwerveControllerConfiguration controllerCfg)
  {
    swerveDrive =
        new SwerveDrive(
            driveCfg,
            controllerCfg,
            Constants.MAX_SPEED,
            new Pose2d(
                new Translation2d(
                    Meter.of(2),
                    Meter.of(0)),
                Rotation2d.fromDegrees(0)));
  }

  @Override
  public void periodic()
  {
  }

  @Override
  public void simulationPeriodic()
  {
  }

  /**
   * Setup AutoBuilder for PathPlanner.
   */
  public void setupPathPlanner()
  {
    RobotConfig config;

    try
    {
      config =
          RobotConfig.fromGUISettings();

      final boolean enableFeedforward = true;

      // Configure AutoBuilder last
      AutoBuilder.configure(
          this::getPose,

          // Robot pose supplier
          this::resetOdometry,

          // Method to reset odometry
          // when the auto has a starting pose
          this::getRobotVelocity,

          // ChassisSpeeds supplier.
          // MUST BE ROBOT RELATIVE
          (speedsRobotRelative, moduleFeedForwards) ->
          {
            if (enableFeedforward)
            {
              swerveDrive.drive(
                  speedsRobotRelative,
                  swerveDrive
                      .kinematics
                      .toSwerveModuleStates(
                          speedsRobotRelative),
                  moduleFeedForwards.linearForces());
            }
            else
            {
              swerveDrive.setChassisSpeeds(
                  speedsRobotRelative);
            }
          },

          new PPHolonomicDriveController(

              // Translation PID constants
              new PIDConstants(
                  5.0,
                  0.0,
                  0.0),

              // Rotation PID constants
              new PIDConstants(
                  5.0,
                  0.0,
                  0.0)),

          config,

          () ->
          {
            var alliance =
                DriverStation.getAlliance();

            if (alliance.isPresent())
            {
              return alliance.get()
                  == DriverStation.Alliance.Red;
            }

            return false;
          },

          this);
    }
    catch (Exception e)
    {
      e.printStackTrace();
    }

    // Preload PathPlanner Pathfinding
    PathfindingCommand
        .warmupCommand()
        .schedule();
  }

  /**
   * Get the path follower with events.
   *
   * @param pathName PathPlanner path name.
   * @return PathPlanner path command.
   */
  public Command getAutonomousCommand(
      String pathName)
  {
    return new PathPlannerAuto(pathName);
  }

  /**
   * Use PathPlanner Path finding to go to a point on the field.
   *
   * @param pose Target Pose2d.
   * @return PathFinding command.
   */
  public Command driveToPose(Pose2d pose)
  {
    PathConstraints constraints =
        new PathConstraints(
            swerveDrive.getMaximumChassisVelocity(),
            4.0,
            swerveDrive
                .getMaximumChassisAngularVelocity(),
            Units.degreesToRadians(720));

    return AutoBuilder.pathfindToPose(
        pose,
        constraints,
        edu.wpi.first.units.Units.MetersPerSecond.of(0));
  }

  /**
   * Drive with SwerveSetpointGenerator.
   *
   * @param robotRelativeChassisSpeed Robot relative speeds.
   * @return Command to run.
   */
  private Command driveWithSetpointGenerator(
      Supplier<ChassisSpeeds> robotRelativeChassisSpeed)
      throws IOException, ParseException
  {
    SwerveSetpointGenerator setpointGenerator =
        new SwerveSetpointGenerator(
            RobotConfig.fromGUISettings(),
            swerveDrive
                .getMaximumChassisAngularVelocity());

    AtomicReference<SwerveSetpoint> prevSetpoint =
        new AtomicReference<>(
            new SwerveSetpoint(
                swerveDrive.getRobotVelocity(),
                swerveDrive.getStates(),
                DriveFeedforwards.zeros(
                    swerveDrive.getModules().length)));

    AtomicReference<Double> previousTime =
        new AtomicReference<>();

    return startRun(
        () ->
            previousTime.set(
                Timer.getFPGATimestamp()),

        () ->
        {
          double newTime =
              Timer.getFPGATimestamp();

          SwerveSetpoint newSetpoint =
              setpointGenerator.generateSetpoint(
                  prevSetpoint.get(),
                  robotRelativeChassisSpeed.get(),
                  newTime - previousTime.get());

          swerveDrive.drive(
              newSetpoint.robotRelativeSpeeds(),
              newSetpoint.moduleStates(),
              newSetpoint.feedforwards()
                  .linearForces());

          prevSetpoint.set(newSetpoint);
          previousTime.set(newTime);
        });
  }

  /**
   * Drive with PathPlanner's Setpoint generator.
   *
   * @param fieldRelativeSpeeds Field-relative speeds.
   * @return Command.
   */
  public Command driveWithSetpointGeneratorFieldRelative(
      Supplier<ChassisSpeeds> fieldRelativeSpeeds)
  {
    try
    {
      return driveWithSetpointGenerator(
          () ->
              ChassisSpeeds.fromFieldRelativeSpeeds(
                  fieldRelativeSpeeds.get(),
                  getHeading()));
    }
    catch (Exception e)
    {
      DriverStation.reportError(
          e.toString(),
          true);
    }

    return Commands.none();
  }

  /**
   * Command to characterize drive motors.
   */
  public Command sysIdDriveMotorCommand()
  {
    return SwerveDriveTest.generateSysIdCommand(
        SwerveDriveTest.setDriveSysIdRoutine(
            new Config(),
            this,
            swerveDrive,
            12,
            true),
        3.0,
        5.0,
        3.0);
  }

  /**
   * Command to characterize angle motors.
   */
  public Command sysIdAngleMotorCommand()
  {
    return SwerveDriveTest.generateSysIdCommand(
        SwerveDriveTest.setAngleSysIdRoutine(
            new Config(),
            this,
            swerveDrive),
        3.0,
        5.0,
        3.0);
  }

  /**
   * Returns a command that centers the modules.
   */
  public Command centerModulesCommand()
  {
    return run(
        () ->
            Arrays.asList(swerveDrive.getModules())
                .forEach(
                    it -> it.setAngle(0.0)));
  }

  /**
   * Drive the robot forward.
   */
  public Command driveForward()
  {
    return run(
        () ->
            swerveDrive.drive(
                new Translation2d(1, 0),
                0,
                false,
                false))
        .finallyDo(
            () ->
                swerveDrive.drive(
                    new Translation2d(0, 0),
                    0,
                    false,
                    false));
  }

  /**
   * Replace the swerve module feedforward.
   */
  public void replaceSwerveModuleFeedforward(
      double kS,
      double kV,
      double kA)
  {
    swerveDrive.replaceSwerveModuleFeedforward(
        new SimpleMotorFeedforward(
            kS,
            kV,
            kA));
  }

  /**
   * Command to drive the robot using translative values
   * and heading as angular velocity.
   */
  public Command driveCommand(
      DoubleSupplier translationX,
      DoubleSupplier translationY,
      DoubleSupplier angularRotationX)
  {
    return run(
        () ->
            swerveDrive.drive(
                SwerveMath.scaleTranslation(
                    new Translation2d(
                        translationX.getAsDouble()
                            * swerveDrive
                                .getMaximumChassisVelocity(),

                        translationY.getAsDouble()
                            * swerveDrive
                                .getMaximumChassisVelocity()),
                    0.8),

                Math.pow(
                    angularRotationX.getAsDouble(),
                    3)
                    * swerveDrive
                        .getMaximumChassisAngularVelocity(),

                true,
                false));
  }

  /**
   * Command to drive the robot using translative values
   * and heading as a setpoint.
   */
  public Command driveCommand(
      DoubleSupplier translationX,
      DoubleSupplier translationY,
      DoubleSupplier headingX,
      DoubleSupplier headingY)
  {
    return run(
        () ->
        {
          Translation2d scaledInputs =
              SwerveMath.scaleTranslation(
                  new Translation2d(
                      translationX.getAsDouble(),
                      translationY.getAsDouble()),
                  0.8);

          driveFieldOriented(
              swerveDrive.swerveController
                  .getTargetSpeeds(
                      scaledInputs.getX(),
                      scaledInputs.getY(),
                      headingX.getAsDouble(),
                      headingY.getAsDouble(),
                      swerveDrive
                          .getOdometryHeading()
                          .getRadians(),
                      swerveDrive
                          .getMaximumChassisVelocity()));
        });
  }

  /**
   * Primary drive method.
   */
  public void drive(
      Translation2d translation,
      double rotation,
      boolean fieldRelative)
  {
    swerveDrive.drive(
        translation,
        rotation,
        fieldRelative,
        false);
  }

  /**
   * Drive using field-oriented chassis speeds.
   */
  public void driveFieldOriented(
      ChassisSpeeds velocity)
  {
    swerveDrive.driveFieldOriented(
        velocity);
  }

  /**
   * Drive using a field-oriented supplier.
   */
  public Command driveFieldOriented(
      Supplier<ChassisSpeeds> velocity)
  {
    return run(
        () ->
            swerveDrive.driveFieldOriented(
                velocity.get()));
  }

  /**
   * Drive robot-relative.
   */
  public void drive(
      ChassisSpeeds velocity)
  {
    swerveDrive.drive(velocity);
  }

  /**
   * Get swerve kinematics.
   */
  public SwerveDriveKinematics getKinematics()
  {
    return swerveDrive.kinematics;
  }

  /**
   * Reset odometry.
   */
  public void resetOdometry(
      Pose2d initialHolonomicPose)
  {
    swerveDrive.resetOdometry(
        initialHolonomicPose);
  }

  /**
   * Get current robot pose.
   *
   * This remains YAGSL's pose.
   */
  public Pose2d getPose()
  {
    return swerveDrive.getPose();
  }

  /**
   * Set chassis speeds.
   */
  public void setChassisSpeeds(
      ChassisSpeeds chassisSpeeds)
  {
    swerveDrive.setChassisSpeeds(
        chassisSpeeds);
  }

  /**
   * Post trajectory.
   */
  public void postTrajectory(
      Trajectory trajectory)
  {
    swerveDrive.postTrajectory(
        trajectory);
  }

  /**
   * Reset the YAGSL gyro.
   *
   * NOTE:
   * This remains available for autonomous/YAGSL use.
   * Teleop uses the NavX2 reset in RobotContainer.
   */
  public void zeroGyro()
  {
    swerveDrive.zeroGyro();
  }

  /**
   * Check if red alliance.
   */
  private boolean isRedAlliance()
  {
    var alliance =
        DriverStation.getAlliance();

    return alliance.isPresent()
        ? alliance.get()
            == DriverStation.Alliance.Red
        : false;
  }

  /**
   * Zero YAGSL gyro with alliance.
   */
  public void zeroGyroWithAlliance()
  {
    if (isRedAlliance())
    {
      zeroGyro();

      resetOdometry(
          new Pose2d(
              getPose().getTranslation(),
              Rotation2d.fromDegrees(180)));
    }
    else
    {
      zeroGyro();
    }
  }

  /**
   * Set drive motor brake/coast.
   */
  public void setMotorBrake(
      boolean brake)
  {
    swerveDrive.setMotorIdleMode(
        brake);
  }

  /**
   * Gets YAGSL's current heading.
   *
   * IMPORTANT:
   *
   * This is intentionally NOT the NavX2.
   *
   * PathPlanner autonomous continues using
   * YAGSL's pose/heading.
   */
  public Rotation2d getHeading()
  {
    return getPose().getRotation();
  }

  /**
   * Get target speeds using YAGSL heading.
   */
  public ChassisSpeeds getTargetSpeeds(
      double xInput,
      double yInput,
      double headingX,
      double headingY)
  {
    Translation2d scaledInputs =
        SwerveMath.cubeTranslation(
            new Translation2d(
                xInput,
                yInput));

    return swerveDrive
        .swerveController
        .getTargetSpeeds(
            scaledInputs.getX(),
            scaledInputs.getY(),
            headingX,
            headingY,
            getHeading().getRadians(),
            Constants.MAX_SPEED);
  }

  /**
   * Get target speeds with angle.
   */
  public ChassisSpeeds getTargetSpeeds(
      double xInput,
      double yInput,
      Rotation2d angle)
  {
    Translation2d scaledInputs =
        SwerveMath.cubeTranslation(
            new Translation2d(
                xInput,
                yInput));

    return swerveDrive
        .swerveController
        .getTargetSpeeds(
            scaledInputs.getX(),
            scaledInputs.getY(),
            angle.getRadians(),
            getHeading().getRadians(),
            Constants.MAX_SPEED);
  }

  /**
   * Get field-relative velocity.
   */
  public ChassisSpeeds getFieldVelocity()
  {
    return swerveDrive.getFieldVelocity();
  }

  /**
   * Get robot-relative velocity.
   */
  public ChassisSpeeds getRobotVelocity()
  {
    return swerveDrive.getRobotVelocity();
  }

  /**
   * Get swerve controller.
   */
  public SwerveController getSwerveController()
  {
    return swerveDrive.swerveController;
  }

  /**
   * Get swerve drive configuration.
   */
  public SwerveDriveConfiguration
      getSwerveDriveConfiguration()
  {
    return swerveDrive.swerveDriveConfiguration;
  }

  /**
   * Lock the swerve drive.
   */
  public void lock()
  {
    swerveDrive.lockPose();
  }

  /**
   * Get pitch.
   */
  public Rotation2d getPitch()
  {
    return swerveDrive.getPitch();
  }

  /**
   * Get the underlying YAGSL SwerveDrive.
   */
  public SwerveDrive getSwerveDrive()
  {
    return swerveDrive;
  }
}