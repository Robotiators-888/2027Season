package first.robot.subsystems.Index;

import static org.wpilib.units.Units.*;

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
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import first.robot.Constants.KrakenRequestMode;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.SystemcoreSim;
import org.wpilib.system.RobotController;

public class IndexIOSim implements IndexIO {
        private final VelocityTorqueCurrentFOC velocityTorqueCurrentFOC =
            new VelocityTorqueCurrentFOC(0.0).withSlot(0);
        private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
        private final VelocityVoltage velocityRequest =
            new VelocityVoltage(0).withEnableFOC(true).withSlot(0);
        private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0).withEnableFOC(true);
        private final CoastOut coastRequest = new CoastOut();
        private final StaticBrake brakeRequest = new StaticBrake();
        private final TalonFX m_motor = new TalonFX(1, new CANBus(CANPort.CAN_D13));
        private final TalonFXConfiguration m_motorConfig = new TalonFXConfiguration();
        private final TalonFXSimState m_motorSim = m_motor.getSimState();
        private final DCMotorSim m_physicsSim;
        private final DCMotor motorModel;
        private final double gearRatio;

        private double PastkP = -1.0;
        private double PastkI = -1.0;
        private double PastkD = -1.0;

        public IndexIOSim(DCMotor motorModel, double gearRatio, double moi, boolean hasFollower) {
                this.m_physicsSim = new DCMotorSim(
                    Models.angularPositionFromSysId(IndexConstants.kV, IndexConstants.kA),
                    motorModel);
                this.motorModel = motorModel;
                this.gearRatio = gearRatio;
                configureMotor();
                initSimulation();
        }

        private void configureMotor() {
                m_motorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
                m_motorConfig.CurrentLimits.SupplyCurrentLimit = IndexConstants.kSupplyCurrentLimit;
                m_motorConfig.CurrentLimits.SupplyCurrentLowerLimit =
                    IndexConstants.kSupplyCurrentLowerLimit;
                m_motorConfig.CurrentLimits.SupplyCurrentLowerTime =
                    IndexConstants.kSupplyCurrentLowerTime;
                m_motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
                m_motorConfig.CurrentLimits.StatorCurrentLimit = 800;
                m_motorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
                m_motorConfig.Slot0.kS = IndexConstants.kS;
                m_motorConfig.Slot0.kV = IndexConstants.kV;
                m_motorConfig.Slot0.kA = IndexConstants.kA;
                m_motorConfig.Slot0.kP = IndexConstants.kP;
                m_motorConfig.Slot0.kI = IndexConstants.kI;
                m_motorConfig.Slot0.kD = IndexConstants.kD;
                m_motor.getConfigurator().apply(m_motorConfig);
                m_motor.setPosition(0);
        }

        private void initSimulation() {
            m_motorSim.Orientation = ChassisReference.CounterClockwise_Positive;
            m_motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
        }

        @Override
        public void updateInputs(IndexIOInputs inputs) {
                updateSimulation();
                inputs.connected = true; // How can a virtual motor be disconnected
                inputs.position = Radians.of(m_physicsSim.getAngularPosition());
                inputs.velocity = RadiansPerSecond.of(m_physicsSim.getAngularVelocity());
                inputs.motorVoltage = Volts.of(m_physicsSim.getInputVoltage());
                inputs.supplyVoltage = Volts.of(RobotController.getBatteryVoltage()); // Robot controller may be for real and not simulated systemcore
                inputs.supplyCurrent = Amps.of(m_physicsSim.getSupplyCurrent());
                inputs.statorCurrent = Amps.of(m_physicsSim.getMotorCurrent());
                inputs.torqueCurrent = Amps.of(m_physicsSim.getMotorCurrent());
                inputs.temp = Celsius.of(
                    25.0); // Want to simulate this? Too bad, perfect simulation (made by AI) takes 250 lines lol. WE(Sidh) aren't understanding and writing all that
                // inputs.connected = m_motor.isConnected();
                // inputs.position = m_motor.getPosition().getValue();
                // inputs.velocity = m_motor.getVelocity().getValue();
                // inputs.motorVoltage = m_motor.getMotorVoltage().getValue();
                // inputs.supplyVoltage = m_motor.getSupplyVoltage().getValue();
                // inputs.supplyCurrent = m_motor.getSupplyCurrent().getValue();
                // inputs.statorCurrent = m_motor.getStatorCurrent().getValue();
                // inputs.torqueCurrent = m_motor.getTorqueCurrent().getValue();
                // inputs.temp = m_motor.getDeviceTemp().getValue();
        }

        @Override
        public void applyOutputs(IndexIOOutputs outputs) {
                // switch (outputs.requestMode) {
                //         case KrakenRequestMode.VelocityVoltage:
                //                 m_physicsSim.setAngularVelocity(outputs.velocity.in(RadiansPerSecond));
                //                 break;
                //         case KrakenRequestMode.VelocityTorqueCurrentFOC:
                //                 m_physicsSim.setAngularVelocity(outputs.velocity.in(RadiansPerSecond));
                //                 break;
                //         case KrakenRequestMode.DutyCycle:
                //                 m_physicsSim.setInputVoltage(
                //                     outputs.dutyCyclePercent * RobotController.getBatteryVoltage());
                //                 break;
                //         case KrakenRequestMode.VoltageOut:
                //                 m_physicsSim.setInputVoltage(outputs.voltage.in(Volts));
                //                 break;
                //         case KrakenRequestMode.Brake:
                //                 m_physicsSim.setAngularVelocity(0.0);
                //                 break;
                //         case KrakenRequestMode.Coast:
                //                 m_physicsSim.setAngularVelocity(0.0);
                //                 break;
                // }
                // indexConfig.Slot0.kP = outputs.kP;
                // indexConfig.Slot0.kI = outputs.kI;
                // indexConfig.Slot0.kD = outputs.kD;
                // SkibidiRizz.getConfigurator().apply(indexConfig);
                switch (outputs.requestMode) {
                        case KrakenRequestMode.VelocityVoltage:
                                m_motor.setControl(
                                    velocityRequest.withVelocity(outputs.velocity));
                                break;
                        case KrakenRequestMode.VelocityTorqueCurrentFOC:
                                m_motor.setControl(
                                    velocityTorqueCurrentFOC.withVelocity(outputs.velocity));
                                break;
                        case KrakenRequestMode.DutyCycle:
                                m_motor.setControl(
                                    dutyCycleRequest.withOutput(outputs.dutyCyclePercent));
                                break;
                        case KrakenRequestMode.VoltageOut:
                                m_motor.setControl(voltageRequest.withOutput(outputs.voltage));
                                break;
                        case KrakenRequestMode.Brake:
                                m_motor.setControl(brakeRequest);
                                break;
                        case KrakenRequestMode.Coast:
                                m_motor.setControl(coastRequest);
                                break;
                }

                if (PastkP != outputs.kP || PastkI != outputs.kI || PastkD != outputs.kD) {
                        m_motorConfig.Slot0.kP = outputs.kP;
                        m_motorConfig.Slot0.kI = outputs.kI;
                        m_motorConfig.Slot0.kD = outputs.kD;
                        m_motor.getConfigurator().apply(m_motorConfig);
                }

                PastkP = outputs.kP;
                PastkI = outputs.kI;
                PastkD = outputs.kD;
        }

        private void updateSimulation() {
          // 1. Update battery voltage sag from simulated current draw
          SystemcoreSim.setVInVoltage(
              // BatterySim.calculateDefaultBatteryLoadedVoltage(m_physicsSim.getCurrentDrawAmps())
              BatterySim.calculateDefaultBatteryLoadedVoltage(m_physicsSim.getSupplyCurrent())
          );
          m_motorSim.setSupplyVoltage(RobotController.getBatteryVoltage());

          // 2. Read applied motor voltage (handles Voltage, Velocity, MotionMagic, and TorqueCurrentFOC)
          var appliedVoltage = m_motorSim.getMotorVoltageMeasure();

          // 3. Step the physics model forward by 20 ms
          m_physicsSim.setInputVoltage(appliedVoltage.in(Volts));
          m_physicsSim.update(0.020);

          // 4. Feed pre-gearbox rotor kinematics back into TalonFXSimState
          // Note: TalonFXSimState ALWAYS expects raw rotor units, even when SensorToMechanismRatio is set!
          m_motorSim.setRawRotorPosition(Radians.of(m_physicsSim.getAngularPosition()).times(gearRatio));
          m_motorSim.setRotorVelocity(RadiansPerSecond.of(m_physicsSim.getAngularVelocity()).times(gearRatio));
        }
}

/*

package frc.robot.subsystems;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.plant.LinearSystemId;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;

public class KrakenSimSubsystem extends SubsystemBase {
  private static final double kGearRatio = 10.0;
  private static final double kMomentOfInertiaKgM2 = 0.005;

  // Hardware & CANBus (Systemcore / 2027 syntax)
  private final TalonFX m_motor = new TalonFX(1, new CANBus("can_s0"));
  private final TalonFXSimState m_motorSim = m_motor.getSimState();

  // Pre-allocated Control Requests (zero garbage collection in periodic loops)
  private final DutyCycleOut m_dutyCycleReq = new DutyCycleOut(0.0);
  private final VelocityVoltage m_velocityReq = new VelocityVoltage(0.0).withSlot(0);
  private final MotionMagicVoltage m_motionMagicReq = new MotionMagicVoltage(0.0).withSlot(0);
  private final TorqueCurrentFOC m_torqueCurrentReq = new TorqueCurrentFOC(0.0);
  private final NeutralOut m_neutralReq = new NeutralOut();

  // WPILib 2027 Physics Plant
  private final DCMotor m_krakenPlant = DCMotor.getKrakenX60Foc(1);
  private final DCMotorSim m_physicsSim = new DCMotorSim(
      LinearSystemId.createDCMotorSystem(m_krakenPlant, kMomentOfInertiaKgM2, kGearRatio),
      m_krakenPlant
  );

  public KrakenSimSubsystem() {
    configureMotor();
    initSimulation();
  }

  private void configureMotor() {
    var config = new TalonFXConfiguration();

    // Neutral & Current Limits
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.CurrentLimits.StatorCurrentLimit = 80.0;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 40.0;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;

    // Gear ratio on-board so Phoenix 6 reports mechanism rotations/RPS directly
    config.Feedback.SensorToMechanismRatio = kGearRatio;

    // Slot 0 Gains (Tuned in mechanism units: Volts, Rotations, RPS)
    config.Slot0.kS = 0.15; // Static friction (V)
    config.Slot0.kV = 1.20; // Velocity feedforward (V / mechanism RPS)
    config.Slot0.kA = 0.05; // Acceleration feedforward (V / mechanism RPS^2)
    config.Slot0.kP = 12.0; // Proportional gain
    config.Slot0.kD = 0.20; // Derivative gain

    // Motion Magic Constraints (Mechanism units)
    config.MotionMagic.MotionMagicCruiseVelocity = 8.0;  // 8 mechanism RPS
    config.MotionMagic.MotionMagicAcceleration = 16.0;   // 16 mechanism RPS^2

    m_motor.getConfigurator().apply(config);
  }

  private void initSimulation() {
    m_motorSim.Orientation = ChassisReference.CounterClockwise_Positive;
    m_motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
  }

  // --- Control Request Methods ---

  public void setDutyCycle(double percentOutput) {
    m_motor.setControl(m_dutyCycleReq.withOutput(percentOutput));
  }

  public void setTargetVelocity(AngularVelocity mechanismVelocity) {
    m_motor.setControl(m_velocityReq.withVelocity(mechanismVelocity));
  }

  public void setTargetPosition(Angle mechanismPosition) {
    m_motor.setControl(m_motionMagicReq.withPosition(mechanismPosition));
  }

  public void setTorqueCurrent(Current statorAmps) {
    m_motor.setControl(m_torqueCurrentReq.withOutput(statorAmps));
  }

  public void stop() {
    m_motor.setControl(m_neutralReq);
  }

  // --- Simulation Loop ---

  @Override
  public void simulationPeriodic() {
    // 1. Update battery voltage sag from simulated current draw
    RoboRioSim.setVInVoltage(
        BatterySim.calculateDefaultBatteryLoadedVoltage(m_physicsSim.getCurrentDrawAmps())
    );
    m_motorSim.setSupplyVoltage(RobotController.getBatteryVoltage());

    // 2. Read applied motor voltage (handles Voltage, Velocity, MotionMagic, and TorqueCurrentFOC)
    var appliedVoltage = m_motorSim.getMotorVoltageMeasure();

    // 3. Step the physics model forward by 20 ms
    m_physicsSim.setInputVoltage(appliedVoltage.in(Volts));
    m_physicsSim.update(0.020);

    // 4. Feed pre-gearbox rotor kinematics back into TalonFXSimState
    // Note: TalonFXSimState ALWAYS expects raw rotor units, even when SensorToMechanismRatio is set!
    m_motorSim.setRawRotorPosition(m_physicsSim.getAngularPosition().times(kGearRatio));
    m_motorSim.setRotorVelocity(m_physicsSim.getAngularVelocity().times(kGearRatio));
  }
}


*/