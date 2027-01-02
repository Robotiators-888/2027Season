package first.robot.subsystems.Index;

import first.robot.Constants.KrakenRequestMode;

public final class IndexConstants {
        public static final int kIndexMotorCANID = 20;

        public static final double kSupplyCurrentLimit = 30.0;
        public static final double kSupplyCurrentLowerLimit = 15.0;
        public static final double kSupplyCurrentLowerTime = 1.0;
        public static final KrakenRequestMode kDefaultRequestMode = KrakenRequestMode.Coast;


        public static final double kP = 0.0;
        public static final double kI = 0.0;
        public static final double kD = 0.0;

        public static final double kS = 0.0;
        public static final double kV = 0.0;
        public static final double kA = 1.0; // This value must not be zero for sim
}