package first.robot.subsystems.Index;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

import first.robot.Constants.KrakenRequestMode;
import org.wpilib.hardware.bus.CANPort;

public class IndexIOReal implements IndexIO {
        private final VelocityTorqueCurrentFOC velocityTorqueCurrentFOC =
            new VelocityTorqueCurrentFOC(0.0).withSlot(0);
        private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
        private final VelocityVoltage velocityRequest =
            new VelocityVoltage(0).withEnableFOC(true).withSlot(0);
        private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0).withEnableFOC(true);
        private final CoastOut coastRequest = new CoastOut();
        private final StaticBrake brakeRequest = new StaticBrake();
        private final TalonFX IndexMotor =
            new TalonFX(IndexConstants.kIndexMotorCANID, new CANBus(CANPort.CAN_S3));
        private final TalonFXConfiguration indexConfig = new TalonFXConfiguration();

        private double PastkP = -1.0;
        private double PastkI = -1.0;
        private double PastkD = -1.0;

        public IndexIOReal() {
                indexConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
                indexConfig.CurrentLimits.SupplyCurrentLimit = IndexConstants.kSupplyCurrentLimit;
                indexConfig.CurrentLimits.SupplyCurrentLowerLimit =
                    IndexConstants.kSupplyCurrentLowerLimit;
                indexConfig.CurrentLimits.SupplyCurrentLowerTime =
                    IndexConstants.kSupplyCurrentLowerTime;
                indexConfig.CurrentLimits.StatorCurrentLimitEnable=true;
                indexConfig.CurrentLimits.StatorCurrentLimit=800;
                indexConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
                indexConfig.Slot0.kS = IndexConstants.kS;
                indexConfig.Slot0.kV = IndexConstants.kV;
                indexConfig.Slot0.kA = IndexConstants.kA;
                indexConfig.Slot0.kP = IndexConstants.kP;
                indexConfig.Slot0.kI = IndexConstants.kI;
                indexConfig.Slot0.kD = IndexConstants.kD;
                IndexMotor.getConfigurator().apply(indexConfig);
                IndexMotor.setPosition(0);
        }

        @Override
        public void updateInputs(IndexIOInputs inputs) {
                inputs.connected = IndexMotor.isConnected();
                inputs.position = IndexMotor.getPosition().getValue();
                inputs.velocity = IndexMotor.getVelocity().getValue();
                inputs.motorVoltage = IndexMotor.getMotorVoltage().getValue();
                inputs.supplyVoltage = IndexMotor.getSupplyVoltage().getValue();
                inputs.supplyCurrent = IndexMotor.getSupplyCurrent().getValue();
                inputs.statorCurrent = IndexMotor.getStatorCurrent().getValue();
                inputs.torqueCurrent = IndexMotor.getTorqueCurrent().getValue();
                inputs.temp = IndexMotor.getDeviceTemp().getValue();
        }// Help I cant undo. Is it fixed? What did u do?
 
        @Override
        public void applyOutputs(IndexIOOutputs outputs) {
                switch (outputs.requestMode) {
                        case KrakenRequestMode.VelocityVoltage:
                                IndexMotor.setControl(
                                    velocityRequest.withVelocity(outputs.velocity));
                                break;
                        case KrakenRequestMode.VelocityTorqueCurrentFOC:
                                IndexMotor.setControl(
                                    velocityTorqueCurrentFOC.withVelocity(outputs.velocity));
                                break;
                        case KrakenRequestMode.DutyCycle:
                                IndexMotor.setControl(
                                    dutyCycleRequest.withOutput(outputs.dutyCyclePercent));
                                break;
                        case KrakenRequestMode.VoltageOut:
                                IndexMotor.setControl(voltageRequest.withOutput(outputs.voltage));
                                break;
                        case KrakenRequestMode.Brake:
                                IndexMotor.setControl(brakeRequest);
                                break;
                        case KrakenRequestMode.Coast:
                                IndexMotor.setControl(coastRequest);
                                break;
                }

                if (PastkP != outputs.kP || PastkI != outputs.kI || PastkD != outputs.kD) {
                        indexConfig.Slot0.kP = outputs.kP;
                        indexConfig.Slot0.kI = outputs.kI;
                        indexConfig.Slot0.kD = outputs.kD;
                        IndexMotor.getConfigurator().apply(indexConfig);
                }

                PastkP = outputs.kP;
                PastkI = outputs.kI;
                PastkD = outputs.kD;
        }
}