// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
 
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
  public static final double LOOP_TIME  = 0.13; //s, 20ms + 110ms sprk max velocity lag
  public static final double MAX_SPEED  = Units.feetToMeters(20);
  // Maximum speed of the robot in meters per second, used to limit acceleration.
public static final Object CHASSIS = null;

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

    public static final class ShooterConstants //top/height
  {
    public static final double SHOOTSPIT_KS = 1; //get motor moving
    public static final double SHOOTSPIT_KV = 7.5; //velocity gain
    public static final double SHOOTSPIT_KA = .95; // acceleration
    public static final double SHOOTSPIT_FAR = .87;
    public static final double SHOOTSPIT_MID = .8;
    public static final double SHOOTSPIT_TRENCH = .85;
    public static final double SHOOTSPIT_FIELD = .9;
    public static final double SHOOTSPIT_AUTO = .75;
    public static final double SHOOTSPIT_HUB = .75;
    public static final double SHOOTSPIT_DEPOT = .805;

  }

   public static final class Shooter2Constants //bottom/distance
  {
    public static final double SHOOTSPIT_KS = 1; //get motor moving
    public static final double SHOOTSPIT_KV = 7; //velocity gain
    public static final double SHOOTSPIT_KA = 1; // acceleration
    public static final double SHOOTSPIT_FAR = .215;
    public static final double SHOOTSPIT_AUTO = .0001;
    public static final double SHOOTSPIT_MID = .11;
    public static final double SHOOTSPIT_TRENCH = .11;
    public static final double SHOOTSPIT_FIELD = 1;
    public static final double SHOOTSPIT_HUB = .0001; //speed of bottom shooter when shooting from hub, may need to be changed
    public static final double SHOOTSPIT_DEPOT = .70;// speed of bottom shooter when shooting from depot, may need to be changed
  }


  public static final class IntakeConstants {
    public static final double SHOOTSPIT_KS = 0.7; //get motor moving
    public static final double SHOOTSPIT_KV = 3; //velocity gain
    public static final double SHOOTSPIT_KA = 0.15; // acceleration
    public static final double INTAKE_AUTO_SLURP = .6;  
    public static final double INTAKE_SLURP = .25;    //speed of intake when slurping
    public static final double INTAKE_PUKE = -.25; 
    
    
  }

  public static final class KickerConstants {

    public static final double KICKERKICK = .9;//speed of kicker when kicking

  }

  public static final class PivotConstants {

    public static final double PIVOT_KP = 2.3;
    public static final double PIVOT_KI = 0.0; 
    public static final double PIVOT_KD = 0.0;
    public static final double PIVOT_STARTING_POS = .15;
    public static final double PIVOT_STOW_POS = .25;
    public static final double PIVOT_INTAKE_POS = 0.51;
    public static final double PIVOT_AUTO_POS = .51;


  }

  public static final class ClimbConstants {

    public static final double CLIMB_UP = -0.4;
    public static final double CLIMB_DOWN = 0.4;
    public static final double CLIMB_POS = 0.4;

}

public static final class AgitatorConstants{

  public static final double AGITATOR_SPIN = .7; 
}


public static final class Agitator2Constants{

  public static final double AGITATOR_SPIN = .7;
}

}
