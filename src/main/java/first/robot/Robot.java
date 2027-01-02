package first.robot;

import com.ctre.phoenix6.HootAutoReplay;
import com.ctre.phoenix6.HootReplay;
import com.ctre.phoenix6.SignalLogger;

import first.robot.utils.FullSubsystem;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.datalog.DataLogWriter;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;
import org.wpilib.system.DataLogManager;
import org.wpilib.tunable.Tunables;

public class Robot extends LoggedRobot {
        // @SuppressWarnings("unused")
        // private final HootReplay replay = new HootReplay("./logs/example.hoot");

        private Command autonomousCommand;
        private final RobotContainer container;

        /* log and replay timestamp and Driver Station data */
        // private final HootAutoReplay timeAndDSReplay = new HootAutoReplay()
                                                        //    .withTimestampReplay()
                                                        //    .withDriverStationReplay()
                                                        //    .withJoystickReplay();

        public Robot() {
                Logger.recordMetadata("ProjectName", "2027Season"); // Set a metadata value

                if (isReal()) {
                        Logger.addDataReceiver(
                            new WPILOGWriter()); // Log to a USB stick ("/U/logs")
                        Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
                        // try {
                                // DriverStation.startDataLog(new DataLogWriter("/U/logs"));
                        // } catch (Exception e) {
                                // System.out.println(
                                    // "Failed to start DriverStation loging, exception: " + e);
                        // }
                        // Should enable this
                        Logger.enablePowerDistributionLogging(
                            new PowerDistribution(CANPort.CAN_S0, 1, ModuleType.REV));
                        Logger.setVendorLogDirectory(
                            "/home/systemcore/logs/"); // Capture vendor logs
                } else {
                        Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
                        // setUseTiming(false); // Run as fast as possible
                        // String logPath =
                            // LogFileUtil.findReplayLog(); // Pull the replay log from AdvantageScope
                                                         // (or prompt the user)
                        // Logger.setReplaySource(new WPILOGReader(logPath)); // Read replay log
                        // Logger.addDataReceiver(
                            // new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim"))
                                // .withNoCompression()); // Save outputs to a new log
                        // DataLogManager.start();
                        // DriverStation.startDataLog(DataLogManager.getLog());
                }
                Logger.start(); // Start logging! No more data receivers, replay sources, or
                                // metadata values may be added.
                SignalLogger.start();
                Tunables.publishBoolean("IsSim", () -> Robot.isSim(), (_)->{});
                Logger.recordOutput("Test", true);
                container = new RobotContainer();
        }

        public static boolean isSim() {
                return !isReal();
        }

        @Override
        public void robotPeriodic() {
                CommandScheduler.getInstance().run();
                FullSubsystem.runAllPeriodicAfterScheduler();
        }

        @Override
        public void disabledStart() {}

        @Override
        public void disabledPeriodic() {}

        @Override
        public void disabledEnd() {}

        @Override
        public void autonomousStart() {
                autonomousCommand = container.getAutonomousCommand();

                if (autonomousCommand != null) {
                        CommandScheduler.getInstance().schedule(autonomousCommand);
                }
        }

        @Override
        public void autonomousPeriodic() {}

        @Override
        public void autonomousEnd() {}

        @Override
        public void teleopStart() {
                if (autonomousCommand != null) {
                        CommandScheduler.getInstance().cancel(autonomousCommand);
                }
        }

        @Override
        public void teleopPeriodic() {}

        @Override
        public void teleopEnd() {}

        @Override
        public void utilityStart() {
                CommandScheduler.getInstance().cancelAll();
        }

        @Override
        public void utilityPeriodic() {}

        @Override
        public void utilityEnd() {}

        @Override
        public void simulationStart() {}

        @Override
        public void simulationPeriodic() {}
}
