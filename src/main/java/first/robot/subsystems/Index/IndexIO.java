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
        public Angle positionRads;
        public AngularVelocity velocityRadsPerSec;
        public Voltage appliedVoltage;
        public Current supplyCurrent;
        public Current torqueCurrent;
        public Temperature tempCelsius;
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
        public double kP; // Will default to 0.0 but should change
        @AutoLogOutput
        public double kI = 0.0;
        @AutoLogOutput
        public double kD = 0.0;
        @AutoLogOutput
        public double kS;
        @AutoLogOutput
        public double kV;
        @AutoLogOutput
        public double kA = 0.0;
    }
    void updateInputs(IndexIOInputs inputs);
    void applyOutputs(IndexIOOutputs outputs);
}