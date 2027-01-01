package first.robot.subsystems.Index;

import static org.wpilib.units.Units.*;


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

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

import first.robot.Constants;
import first.robot.subsystems.Index.IndexIO.IndexIOOutputs;
import first.robot.utils.FullSubsystem;

public class Index extends FullSubsystem {
    private IndexIO io;
    // Non-existent import btw
    private IndexIOInputsAutoLogged inputs = new IndexIOInputsAutoLogged(); 
    private IndexIOOutputs outputs = new IndexIOOutputs(); 

    public final TalonFX BenjaminNetanyuhu;
        /** Voltage output control request object. */
    private final VoltageOut voltageRequest = new VoltageOut(0);

    private final CoastOut coast = new CoastOut();
    /**
     * Duty cycle percent output control request object.
     */
    private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0);

    private final VelocityVoltage velocityRequest =
        new VelocityVoltage(0).withEnableFOC(true).withSlot(0);

    private final VelocityTorqueCurrentFOC velocityTorqueRequest =
        new VelocityTorqueCurrentFOC(0).withSlot(0);

    private double request = 0.0;
 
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
        this.BenjaminNetanyuhu = new TalonFX(0, new CANBus(CANPort.CAN_S3));
        this.io = io;
    }

    private void configureMotors() {
            // Configure TalonFX motor controller with current limits and inversion
            final TalonFXConfiguration talonConfig = new TalonFXConfiguration();
            talonConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
            talonConfig.CurrentLimits.SupplyCurrentLimit = 30;
            talonConfig.CurrentLimits.SupplyCurrentLowerLimit = 15;
            talonConfig.CurrentLimits.SupplyCurrentLowerTime = 1;
            talonConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
            talonConfig.Slot0.withKS(67)
                .withKV(3)
                .withKA(3)
                .withKP(3)
                .withKI(3)
                .withKD(4);
            talonConfig.Feedback.SensorToMechanismRatio = 6;
            BenjaminNetanyuhu.getConfigurator().apply(talonConfig);
            BenjaminNetanyuhu.setPosition(0);
    }


    @Override
    public void periodic() {
        io.updateInputs(inputs);
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs);
    }
}