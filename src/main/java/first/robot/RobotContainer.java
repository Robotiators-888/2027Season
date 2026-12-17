package first.robot;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.RunCommand;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.tunable.Tunables;

import first.robot.Subsystems.Arm;

public class RobotContainer {
    private Arm arm = new Arm();
    private CommandXboxController Driver1;
    public RobotContainer () {
        Driver1 = new CommandXboxController(0);
        arm.setDefaultCommand(new RunCommand(() -> arm.setVolts(0), arm));
        Tunables.publishDouble("ArmVoltage", () -> arm.getVoltage(), (val) -> System.out.println("Value set to " + val));
    }
    public void robotPeriodic () {

    }
    public void teleopPeriodic() {

    }
    public void disabledPeriodic() {

    }
    public void teleopInit() {
        Driver1.a().whileTrue(new RunCommand(() -> arm.setVolts(10), arm));
    }
    public void autonomousInit() {

    }
    public void autonomousPeriodic() {

    }
}