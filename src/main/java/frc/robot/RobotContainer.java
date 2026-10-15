package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.*;
import frc.robot.commands.swervedrive.driveAimatTarget;
import frc.robot.subsystems.*;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;

import java.io.File;

import edu.wpi.first.math.kinematics.ChassisSpeeds;

public class RobotContainer {

  // Controllers
  final CommandXboxController driverXbox = new CommandXboxController(0);
  final CommandXboxController secondXbox = new CommandXboxController(1);

  // Subsystems
  final SwerveSubsystem drivebase = new SwerveSubsystem(
      new File(Filesystem.getDeployDirectory(), "swerve/neo"));

  final IntakeSubsystem m_intake = new IntakeSubsystem();
  final IntakePivotSubsystem m_pivot = new IntakePivotSubsystem();
  final ShooterSubsystem m_shooter = new ShooterSubsystem();
  final ShooterSubsystem2 m_shooter2 = new ShooterSubsystem2();
  final KickerSubsystem m_kicker = new KickerSubsystem();
  final ClimbSubsystem m_climb = new ClimbSubsystem();
  final AgitatorSubsystem m_agitator = new AgitatorSubsystem();

  public static SendableChooser<Command> autoChooser = new SendableChooser<>();

  public RobotContainer() {
    configureBindings();
    configureButtonBindings();
    configureNamedAutoCommands();

    DriverStation.silenceJoystickConnectionWarning(true);

    // ✅ PathPlanner Autos
    autoChooser.addOption("TUNETEST", AutoBuilder.buildAuto("TUNETESTAUTO"));
    autoChooser.addOption("Test Auto 2", AutoBuilder.buildAuto("test2"));

    SmartDashboard.putData("Auto Mode", autoChooser);
    System.out.println(autoChooser.getSelected());
    NamedCommands.registerCommand("test", Commands.print("I EXIST"));
  }

  // ---------------------------
  // Named Commands for markers
  // ---------------------------
  private void configureNamedAutoCommands() {

    NamedCommands.registerCommand("Top Trench",
        new ShooterSpit(m_shooter, Constants.ShooterConstants.SHOOTSPIT_AUTO));

    NamedCommands.registerCommand("Bottom Trench",
        new ShooterSpit2(m_shooter2, Constants.Shooter2Constants.SHOOTSPIT_AUTO));

    NamedCommands.registerCommand("Kicker Start",
        new KickerKick(m_kicker, Constants.KickerConstants.KICKERKICK));

    NamedCommands.registerCommand("Alligate",
        new AgitatorSpin(m_agitator, Constants.AgitatorConstants.AGITATOR_SPIN));

    NamedCommands.registerCommand("Intake Rake",
        new PivotPos(m_pivot, Constants.PivotConstants.PIVOT_INTAKE_POS));

    NamedCommands.registerCommand("Far Shooter",
        Commands.runOnce(() -> {
          m_shooter.setVelocity(Constants.ShooterConstants.SHOOTSPIT_FAR);
          m_shooter2.setVelocity(Constants.Shooter2Constants.SHOOTSPIT_FAR);
        }));
  }

  // ---------------------------
  // Drive setup
  // ---------------------------
  private void configureBindings() {

    drivebase.setDefaultCommand(
        new RunCommand(() -> {

          double xSpeed = driverXbox.getLeftY()
              * drivebase.getSwerveDrive().getMaximumChassisVelocity();

          double ySpeed = driverXbox.getLeftX()
              * drivebase.getSwerveDrive().getMaximumChassisVelocity();

          double omega = driverXbox.getRightX()
              * drivebase.getSwerveDrive().getMaximumChassisAngularVelocity() * 0.8;

          drivebase.getSwerveDrive().driveFieldOriented(
              ChassisSpeeds.fromFieldRelativeSpeeds(
                  xSpeed,
                  ySpeed,
                  -omega,
                  drivebase.getHeading()));

        }, drivebase));
  }

  // ---------------------------
  // Buttons
  // ---------------------------
  private void configureButtonBindings() {

    driverXbox.a().onTrue(Commands.runOnce(drivebase::zeroGyro));

    driverXbox.y().whileTrue(new driveAimatTarget(
        drivebase,
        () -> driverXbox.getLeftY(),
        () -> driverXbox.getLeftX()));

 
    secondXbox.b().whileTrue(new IntakeSlurp(m_intake, Constants.IntakeConstants.INTAKE_SLURP));

    
    secondXbox.leftBumper().onTrue(new PivotPos(m_pivot, Constants.PivotConstants.PIVOT_STOW_POS));
    secondXbox.rightBumper().whileTrue(new PivotPos(m_pivot, Constants.PivotConstants.PIVOT_INTAKE_POS));

    
    driverXbox.rightTrigger().whileTrue(new ShooterSpit(m_shooter, Constants.ShooterConstants.SHOOTSPIT_FAR));
    driverXbox.rightTrigger().whileTrue(new ShooterSpit2(m_shooter2, Constants.Shooter2Constants.SHOOTSPIT_FAR));
    driverXbox.leftTrigger().whileTrue(new ShooterSpit(m_shooter, Constants.ShooterConstants.SHOOTSPIT_TRENCH));
    driverXbox.leftTrigger().whileTrue(new ShooterSpit2(m_shooter2, Constants.Shooter2Constants.SHOOTSPIT_TRENCH));
    driverXbox.leftBumper().whileTrue(new ShooterSpit(m_shooter, Constants.ShooterConstants.SHOOTSPIT_MID));
    driverXbox.leftBumper().whileTrue(new ShooterSpit2(m_shooter2, Constants.Shooter2Constants.SHOOTSPIT_MID));
    driverXbox.rightBumper().whileTrue(new ShooterSpit(m_shooter, Constants.ShooterConstants.SHOOTSPIT_HUB));
    driverXbox.rightBumper().whileTrue(new ShooterSpit2(m_shooter2, Constants.Shooter2Constants.SHOOTSPIT_HUB));
    driverXbox.back().whileTrue(new ShooterSpit(m_shooter, Constants.ShooterConstants.SHOOTSPIT_FIELD));
    driverXbox.back().whileTrue(new ShooterSpit2(m_shooter2, Constants.Shooter2Constants.SHOOTSPIT_FIELD));

    
    secondXbox.a().whileTrue(new ClimbStart(m_climb, Constants.ClimbConstants.CLIMB_POS));
    secondXbox.x().whileTrue(new ClimbLift(m_climb, Constants.ClimbConstants.CLIMB_UP));
    secondXbox.y().whileTrue(new ClimbDown(m_climb, Constants.ClimbConstants.CLIMB_DOWN));

    
    driverXbox.start().whileTrue(new KickerKick(m_kicker, Constants.KickerConstants.KICKERKICK));
    driverXbox.start().whileTrue(new AgitatorSpin(m_agitator, Constants.AgitatorConstants.AGITATOR_SPIN));
  }

  // ---------------------------
  // Autonomous
  // ---------------------------
  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  // ---------------------------
  public void setMotorBrake(boolean brake) {
    drivebase.setMotorBrake(brake);
  }
}