package first.robot.Subsystems;

import org.wpilib.drivers.motor.SparkMini;

public class Arm {
    private SparkMini arm;
    public Arm () {
        arm = new SparkMini(0);
    }
    public void setVolts(double volts) {
        arm.setVoltage(volts);
    }
}
