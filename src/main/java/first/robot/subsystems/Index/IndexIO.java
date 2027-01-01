package first.robot.subsystems.Index;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.units.CurrentUnit;
import org.wpilib.units.TemperatureUnit;
import org.wpilib.units.measure.*;
import com.ctre.phoenix6.controls.ControlRequest;
import first.robot.Constants.KrakenRequestMode;

public interface IndexIO {
    @AutoLog
    public static class IndexIOInputs {
        public boolean connected;
        public Angle position;
        public AngularVelocity velocity;
        public Voltage motorVoltage;
        public Voltage supplyVoltage;
        public Current supplyCurrent;
        public Current statorCurrent;
        public Current torqueCurrent;
        public Temperature temp;
    }
    public static class IndexIOOutputs {
        @AutoLogOutput
        public KrakenRequestMode requestMode = KrakenRequestMode.Coast;

        @AutoLogOutput
        public AngularVelocity velocity = RPM.of(0.0);

        @AutoLogOutput
        public Voltage voltage = Volts.of(0.0);

        @AutoLogOutput
        public double dutyCyclePercent = 0.0;

        @AutoLogOutput
        public double kP = IndexConstants.kP;

        @AutoLogOutput
        public double kI = IndexConstants.kI;

        @AutoLogOutput
        public double kD = IndexConstants.kD;
    }
    void updateInputs(IndexIOInputs inputs);
    void applyOutputs(IndexIOOutputs outputs);
}