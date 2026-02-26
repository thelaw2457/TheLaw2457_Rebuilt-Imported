// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

/** Add your docs here. */
public final class Configs {

    public static final class SparkConfigs {

        public static final SparkMaxConfig SHOOTER_WHEEL_CONFIG = new SparkMaxConfig();
         public static final SparkMaxConfig INTAKE_CONFIG = new SparkMaxConfig();

        static {

            SHOOTER_WHEEL_CONFIG.inverted(false).idleMode(IdleMode.kBrake).smartCurrentLimit(40).voltageCompensation(12);
            INTAKE_CONFIG.inverted(false).idleMode(IdleMode.kBrake).smartCurrentLimit(40).voltageCompensation(12);

        }

    }

}
