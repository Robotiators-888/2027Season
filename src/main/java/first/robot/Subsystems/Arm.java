package first.robot.Subsystems;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.drivers.motor.SparkMini;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

public class Arm extends SubsystemBase {
    private SparkMini arm;
    SparkMax ar;
    public Arm () {
        arm = new SparkMini(0);
        // ar = new SparkMax(0, 0, MotorType.kBrushless);
        ar = null;
    }
    public void setVolts(double volts) {
        arm.setVoltage(volts);
    }
    public double getVoltage () {
        return arm.getVoltage();
    }
}
