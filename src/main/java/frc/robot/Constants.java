// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import swervelib.math.Matter;
 
/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean constants. This
 * class should not be used for any other purpose. All constants should be declared globally (i.e. public static). Do
 * not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants
{

  public static final double ROBOT_MASS = (113.4 - 20.3) * 0.453592; // 32lbs * kg per pound
  public static final Matter CHASSIS    = new Matter(new Translation3d(26, 29, Units.inchesToMeters(8)), ROBOT_MASS);
  public static final double LOOP_TIME  = 0.13; //s, 20ms + 110ms sprk max velocity lag
  public static final double MAX_SPEED  = Units.feetToMeters(13);
  // Maximum speed of the robot in meters per second, used to limit acceleration.

//  public static final class AutonConstants
//  {
//
//    public static final PIDConstants TRANSLATION_PID = new PIDConstants(0.7, 0, 0);
//    public static final PIDConstants ANGLE_PID       = new PIDConstants(0.4, 0, 0.01);
//  }

  public static final class DrivebaseConstants
  {

    // Hold time on motor brakes when disabled
    public static final double WHEEL_LOCK_TIME = 10; // seconds 
  }

  public static class OperatorConstants
  {

    // Joystick Deadband
    public static final double DEADBAND        = 0.1;
    public static final double LEFT_Y_DEADBAND = 0.1;
    public static final double RIGHT_X_DEADBAND = 0.1;
    public static final double TURN_CONSTANT    = 6;
  }

    public static final class ShooterConstants //top
  {
    public static final double SHOOTSPIT_KS = 0.5; //get motor moving
    public static final double SHOOTSPIT_KV = 6.5; //velocity gain
    public static final double SHOOTSPIT_KA = 0.275; // acceleration
    public static final double SHOOTSPIT_FAR = .74;
    public static final double SHOOTSPIT_MID = .74;
    public static final double SHOOTSPIT_TRENCH = .7;
    public static final double SHOOTSPIT_FIELD = .9;
    public static final double SHOOTSPIT_AUTO = .75;
    public static final double SHOOTSPIT_HUB = .85;
    public static final double SHOOTSPIT_DEPOT = .805;

  }

   public static final class Shooter2Constants //bottom
  {
    public static final double SHOOTSPIT_KS = 0.5; //get motor moving
    public static final double SHOOTSPIT_KV = 6.5; //velocity gain
    public static final double SHOOTSPIT_KA = 0.275; // acceleration
    public static final double SHOOTSPIT_FAR = -.645;
    public static final double SHOOTSPIT_AUTO = -.71;
    public static final double SHOOTSPIT_MID = -.515;
    public static final double SHOOTSPIT_TRENCH = -.52;
    public static final double SHOOTSPIT_FIELD = -1;
    public static final double SHOOTSPIT_HUB = -.29; //speed of bottom shooter when shooting from hub, may need to be changed
    public static final double SHOOTSPIT_DEPOT = -.70;// speed of bottom shooter when shooting from depot, may need to be changed
  }


  public static final class IntakeConstants {
    public static final double SHOOTSPIT_KS = 0.6; //get motor moving
    public static final double SHOOTSPIT_KV = 2.3015; //velocity gain
    public static final double SHOOTSPIT_KA = 0.00012; // acceleration
    public static final double INTAKE_SLURP = .8;     //speed of intake when slurping
    
    
    
  }

  public static final class KickerConstants {

    public static final double KICKERKICK = .88;//speed of kicker when kicking

  }

  public static final class PivotConstants {

    public static final double PIVOT_KP = 2.3;
    public static final double PIVOT_KI = 0.0; 
    public static final double PIVOT_KD = 0.0;
    public static final double PIVOT_STARTING_POS = 0.34;
    public static final double PIVOT_STOW_POS = .43;
    public static final double PIVOT_INTAKE_POS = 0.66;
    public static final double PIVOT_AUTO_POS = .51;


  }

  public static final class ClimbConstants {

    public static final double CLIMB_UP = -0.4;
    public static final double CLIMB_DOWN = 0.4;
    public static final double CLIMB_POS = 0.4;

}

public static final class AgitatorConstants{

  public static final double AGITATOR_SPIN = .68; 
}


public static final class Agitator2Constants{

  public static final double AGITATOR_SPIN = .68;
}

}
