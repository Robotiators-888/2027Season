// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import com.ctre.phoenix6.controls.*;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
        /**
         * This enum represents different ways a Kraken motor can be commanded (Used for IO
         * interface pattern outputs).
         * {@link #VelocityVoltage}: Commands the motor using a {@link VelocityVoltage} request with
         * FOC.
         * {@link #VelocityTorqueCurrentFOC}: Commands the motor using a {@link
         * VelocityTorqueCurrentFOC} request.
         * {@link #DutyCycle}: Commands the motor using a {@link DutyCycle} request with FOC.
         * {@link #VoltageOut}: Commands the motor using a {@link VoltageOut} request with FOC.
         * {@link #Brake}: Commands the motor using a {@link StaticBrake} request.
         * {@link #Coast}: Commands the motor using a {@link CoastOut} request.
         */
        public static enum KrakenRequestMode {
                VelocityVoltage,
                VelocityTorqueCurrentFOC,
                DutyCycle,
                VoltageOut,
                Brake,
                Coast
        }

        /** Controller port mapping and driver preferences */
        public static class Operator {
                public static final int kDriver1ControllerPort = 0;
                public static final int kDriver2ControllerPort = 1;
                public static final double kDriveDeadband = 0.1;
        }

        /** Standard field measurements in meters */
        public static final class Field {
                public static final double fieldLength = 1653.2 / 100.0;
                public static final double fieldWidth = 800.1 / 100.0;
        }
}