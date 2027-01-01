package first.robot.subsystems.Index;

import static org.wpilib.units.Units.*;

import java.lang.reflect.Field;
import java.util.function.Supplier;

import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

import first.robot.Constants;
import first.robot.Constants.KrakenRequestMode;
import first.robot.subsystems.Index.IndexIO.IndexIOInputs;
import first.robot.subsystems.Index.IndexIO.IndexIOOutputs;
import first.robot.utils.FullSubsystem;

public class Index extends FullSubsystem {
    private IndexIO io;
    // Non-existent import btw
    private IndexIOInputsAutoLogged inputs = new IndexIOInputsAutoLogged(); 
    private IndexIOOutputs outputs = new IndexIOOutputs(); 
    private static Index INSTANCE = null;

    /**
     * Singleton pattern provider for the index subsystem.
     *
     * @return Single instance of the {@link SUB_Index} subsystem.
     */
    public static Index getInstance(IndexIO io) {
            if (INSTANCE == null) {
                INSTANCE = new Index(io);
            }
            return INSTANCE;
    }

    private Index(IndexIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs);
    }

    public void set(double percent) {
        outputs.requestMode = KrakenRequestMode.DutyCycle;
        outputs.dutyCyclePercent = percent;
    }
    
    public void setVolts(Voltage volts) {
        outputs.requestMode = KrakenRequestMode.VoltageOut;
        outputs.voltage = volts;
    }

    public void setRPM(AngularVelocity velocity) {
        outputs.requestMode = KrakenRequestMode.VelocityTorqueCurrentFOC; // Or VelocityVoltage
        outputs.velocity = velocity;
    }

    public void brake() {
        outputs.requestMode = KrakenRequestMode.Brake;
    }

    public void coast() {
        outputs.requestMode = KrakenRequestMode.Coast;
    }

    public IndexIOInputs getInputsData() {
        IndexIOInputs ret = new IndexIOInputs();
        for(Field f : ret.getClass().getDeclaredFields()) {
            f.setAccessible(true);
            try {
                f.set(ret, f.get((IndexIOInputs) inputs));
            } catch (Exception e) {
                System.out.println("Couldn't set the value in reflection. Exception: " + e);
            }
        }
        return ret;
    }
}