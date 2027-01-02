package first.robot.subsystems.Index;

import first.robot.Constants.KrakenRequestMode;
import first.robot.subsystems.Index.IndexIO.IndexIOInputs;
import first.robot.subsystems.Index.IndexIO.IndexIOOutputs;
import first.robot.utils.FullSubsystem;
import java.lang.reflect.Field;

import org.littletonrobotics.junction.Logger;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

public class Index extends FullSubsystem {
        private IndexIO io;
        // Non-existent import btw
        private IndexIOInputsAutoLogged inputs = new IndexIOInputsAutoLogged();
        private IndexIOOutputs outputs = new IndexIOOutputs();
        private static Index INSTANCE = null;

        /**
         * Singleton pattern provider for the index subsystem.
         *
         * @return Single instance of the {@link Index} subsystem.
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
                Logger.processInputs("Index", inputs);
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
                outputs.requestMode =
                    KrakenRequestMode.VelocityTorqueCurrentFOC; // Or VelocityVoltage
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
                for (Field f : ret.getClass().getDeclaredFields()) {
                        f.setAccessible(true);
                        try {
                                f.set(ret, f.get((IndexIOInputs) inputs));
                        } catch (Exception e) {
                                System.out.println(
                                    "Couldn't set the value in reflection. Exception: " + e);
                        }
                }
                return ret;
        }
}