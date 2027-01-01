package first.robot.subsystems.Index;

import static org.wpilib.units.Units.*;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.estimator.DCMotorBiasEstimator;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.LinearSystemSim;
import org.wpilib.system.RobotController;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;

import first.robot.Constants.KrakenRequestMode;


public class IndexIOSim implements IndexIO {
    private final TalonFX m_motor = new TalonFX(1, new CANBus(CANPort.CAN_D13));
    private final TalonFXSimState m_motorSim = m_motor.getSimState();
    private final DCMotorSim motor;
    private final DCMotor motorModel;

    public IndexIOSim(DCMotor motorModel, double reduction, double moi, boolean hasFollower) {
        this.motor = new DCMotorSim(Models.angularPositionFromSysId(IndexConstants.kV, IndexConstants.kA), motorModel);
        this.motorModel = motorModel;
    }

    @Override
    public void updateInputs(IndexIOInputs inputs) {
        inputs.connected = true; // How can a virtual motor be disconnected
        inputs.motorVoltage = Volts.of(motor.getInputVoltage());
        inputs.position = Radians.of(motor.getAngularPosition());
        inputs.supplyCurrent = Amps.of(motor.getSupplyCurrent());
        inputs.statorCurrent = Amps.of(motor.getMotorCurrent());
        inputs.torqueCurrent = Amps.of(motor.getMotorCurrent());
        inputs.supplyVoltage = Volts.of(RobotController.getBatteryVoltage());
        inputs.temp = Celsius.of(25.0); // Want to simulate this. Too bad, perfect simulation (made by AI) takes 250 lines lol. WE aren't understanding and writing all that
    }

    @Override
    public void applyOutputs(IndexIOOutputs outputs) {
        switch (outputs.requestMode) {
            case KrakenRequestMode.VelocityVoltage:
                motor.setAngularVelocity(outputs.velocity.in(RadiansPerSecond));
                break;
            case KrakenRequestMode.VelocityTorqueCurrentFOC:
                motor.setAngularVelocity(outputs.velocity.in(RadiansPerSecond));
                break;
            case KrakenRequestMode.DutyCycle:
                motor.setInputVoltage(outputs.dutyCyclePercent*RobotController.getBatteryVoltage());
                break;
            case KrakenRequestMode.VoltageOut:
                motor.setInputVoltage(outputs.voltage.in(Volts));
                break;
            case KrakenRequestMode.Brake:
                motor.setAngularVelocity(0.0);
                break;
            case KrakenRequestMode.Coast:
                motor.setAngularVelocity(0.0);
                break;
        }

            // indexConfig.Slot0.kP = outputs.kP;
            // indexConfig.Slot0.kI = outputs.kI;
            // indexConfig.Slot0.kD = outputs.kD;
            // SkibidiRizz.getConfigurator().apply(indexConfig);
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