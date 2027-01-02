package first.robot.subsystems.Index;

import static org.wpilib.units.Units.*;

import first.robot.Constants.KrakenRequestMode;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.GenerateBlank;
import org.wpilib.units.measure.*;

/*
    How the IO pattern works:
    You define an interface that has the updateInputs and applyOutputs methods and classes for inputs and outputs.
    The inputs class will contain any data from the motors/implementation that the program needs (position, velocity, current, etc).
    The inputs class has the @AutoLog annotation so that all of the data gets logged (You generally want to log all data from motors).
    Make sure to use the generated autologged inputs class (will have the same name but ends in AutoLogged and inherits from the origional class) inside of the subsystem so the logging actually works.
    The outputs class contains data (or "commands") that the subsystem sends to the motors/implementation for it to do stuff (e.g. the target rpm/position).
    The outputs class can optionally include the @AutoLogOutput on some of its fields to log them as well (e.g. the target rpm/position).
    The updateInputs method should be implemented so that it fetches data from motors and updates the parameter accordingly (getting the position, velocity, current, etc and updating the fields of the parameter accordingly).
    The applyOutputs method should be implemented so that it commands motors according to what the parameter specifies (setting the rpm/position of the motor according to the data in the parameter).
    The @GenerateBlank annotation creates a blank implementation of the interface with the name of the interface and "Blank" at the end (useful for replay mode)
*/

/**
 * Interface that provides a way for {@link Index} to interact with different motor backend
 * implementations
 */
@GenerateBlank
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
                @AutoLogOutput public KrakenRequestMode requestMode = IndexConstants.kDefaultRequestMode;

                @AutoLogOutput public AngularVelocity velocity = RPM.of(0.0);

                @AutoLogOutput public Voltage voltage = Volts.of(0.0);

                @AutoLogOutput public double dutyCyclePercent = 0.0;

                @AutoLogOutput public double kP = IndexConstants.kP;

                @AutoLogOutput public double kI = IndexConstants.kI;

                @AutoLogOutput public double kD = IndexConstants.kD;
        }
        void updateInputs(IndexIOInputs inputs);
        void applyOutputs(IndexIOOutputs outputs);
}