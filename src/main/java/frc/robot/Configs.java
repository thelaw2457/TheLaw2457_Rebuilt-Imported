// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.revrobotics.spark.config.EncoderConfig;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

/** Add your docs here. */
public final class Configs {

    public static final class SparkConfigs {

        public static final SparkMaxConfig SHOOTER_WHEEL_CONFIG = new SparkMaxConfig();
        public static final SparkMaxConfig SHOOTER_WHEEL2_CONFIG = new SparkMaxConfig();
        //public static final EncoderConfig SHOOTER_ENCODER_CONFIG = new EncoderConfig();
         public static final SparkMaxConfig INTAKE_CONFIG = new SparkMaxConfig();
         public static final SparkMaxConfig INTAKEPIVOT_CONFIG = new SparkMaxConfig();
         public static final SparkMaxConfig KICKER_CONFIG = new SparkMaxConfig();
         public static final SparkMaxConfig CLIMB_CONFIG = new SparkMaxConfig();
         public static final SparkMaxConfig AGITATOR_CONFIG = new SparkMaxConfig();
         public static final SparkMaxConfig AGITATOR2_CONFIG = new SparkMaxConfig();

        static {

            SHOOTER_WHEEL_CONFIG.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder).pid(0.0002, 0.0, 0.0).velocityFF(0.17).outputRange(-1, 1);

            SHOOTER_WHEEL_CONFIG.encoder.positionConversionFactor(1.0).velocityConversionFactor(1.0);

            INTAKE_CONFIG.inverted(true).idleMode(IdleMode.kBrake).smartCurrentLimit(40).voltageCompensation(12);

            CLIMB_CONFIG.inverted(true).idleMode(IdleMode.kBrake).smartCurrentLimit(40).voltageCompensation(12);

             AGITATOR_CONFIG.inverted(false).idleMode(IdleMode.kCoast).smartCurrentLimit(40).voltageCompensation(12);

              AGITATOR2_CONFIG.inverted(true).idleMode(IdleMode.kCoast).smartCurrentLimit(40).voltageCompensation(12);

            INTAKEPIVOT_CONFIG.inverted(true).idleMode(IdleMode.kBrake).smartCurrentLimit(40).voltageCompensation(12);

            KICKER_CONFIG.inverted(false).idleMode(IdleMode.kCoast).smartCurrentLimit(40).voltageCompensation(12);
             SHOOTER_WHEEL2_CONFIG.inverted(true).idleMode(IdleMode.kCoast).smartCurrentLimit(40).voltageCompensation(12);

        }

    }

}
