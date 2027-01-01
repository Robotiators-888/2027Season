package first.robot.subsystems.Index;

import static org.wpilib.units.Units.RPM;

import org.wpilib.hardware.bus.CANPort;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ControlModeValue;

import first.robot.Constants.KrakenRequestMode;

import org.wpilib.units.measure.*;

public class IndexIOReal implements IndexIO {
    private final VelocityTorqueCurrentFOC velocityTorqueCurrentFOC = new VelocityTorqueCurrentFOC(0.0).withSlot(0);
    private final VoltageOut voltageRequest = new VoltageOut(0);
    private final VelocityVoltage velocityRequest =
            new VelocityVoltage(0).withEnableFOC(true).withSlot(0);
    private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0);
    private final TalonFX SkibidiRizz = new TalonFX(IndexConstants.SkibidiRizz_CANID, new CANBus(CANPort.CAN_S3));
    private final TalonFXConfiguration indexConfig = new TalonFXConfiguration();
    private final CoastOut coastRequest = new CoastOut();
    private final StaticBrake brakeRequest = new StaticBrake();

    private double PastkP = -1.0;
    private double PastkI = -1.0;
    private double PastkD = -1.0;

    public IndexIOReal () {
        indexConfig.Slot0.kP = IndexConstants.kP;
        indexConfig.Slot0.kI = IndexConstants.kI;
        indexConfig.Slot0.kD = IndexConstants.kD;
        SkibidiRizz.getConfigurator().apply(indexConfig);
    }
    
    @Override
    public void updateInputs(IndexIOInputs inputs) {
        inputs.connected = SkibidiRizz.isConnected();
        inputs.position = SkibidiRizz.getPosition().getValue();
        inputs.velocity = SkibidiRizz.getVelocity().getValue();
        inputs.motorVoltage = SkibidiRizz.getMotorVoltage().getValue();
        inputs.supplyVoltage = SkibidiRizz.getSupplyVoltage().getValue();
        inputs.supplyCurrent = SkibidiRizz.getSupplyCurrent().getValue();
        inputs.torqueCurrent = SkibidiRizz.getTorqueCurrent().getValue();
        inputs.temp = SkibidiRizz.getDeviceTemp().getValue();        
    }

    @Override
    public void applyOutputs(IndexIOOutputs outputs) {
        switch (outputs.requestMode) {
            case KrakenRequestMode.VelocityVoltage:
                SkibidiRizz.setControl(velocityRequest.withVelocity(outputs.velocity));
                break;
            case KrakenRequestMode.VelocityTorqueCurrentFOC:
                SkibidiRizz.setControl(velocityTorqueCurrentFOC.withVelocity(outputs.velocity));
                break;
            case KrakenRequestMode.DutyCycle:
                SkibidiRizz.setControl(dutyCycleRequest.withOutput(outputs.dutyCyclePercent));
                break;
            case KrakenRequestMode.VoltageOut:
                SkibidiRizz.setControl(voltageRequest.withOutput(outputs.voltage));
                break;
            case KrakenRequestMode.Brake:
                SkibidiRizz.setControl(brakeRequest);
                break;
            case KrakenRequestMode.Coast:
                SkibidiRizz.setControl(coastRequest);
                break;
        }

        if (PastkP != outputs.kP || PastkI != outputs.kI || PastkD != outputs.kD) {
            indexConfig.Slot0.kP = outputs.kP;
            indexConfig.Slot0.kI = outputs.kI;
            indexConfig.Slot0.kD = outputs.kD;
            SkibidiRizz.getConfigurator().apply(indexConfig);
        }

        PastkP = outputs.kP; 
        PastkI = outputs.kI;
        PastkD = outputs.kD;
    }
}