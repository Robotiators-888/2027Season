package first.robot.subsystems.Index;

import org.wpilib.hardware.bus.CANPort;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;

public class IndexIOReal implements IndexIO {
    
    TalonFX SkibidiRizz = new TalonFX(IndexConstants.SkibidiRizz_CANID, new CANBus(CANPort.CAN_S3));
    
    @Override
    public void updateInputs(IndexIOInputs inputs) {
        
    }
    @Override
    public void applyOutputs(IndexIOOutputs outputs) {

    }
}