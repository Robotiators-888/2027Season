package first.robot;

import first.robot.Subsystems.Arm;

public class RobotContainer {
    private Arm arm = new Arm();
    public RobotContainer () {
        // Lots of code
    }
    public void robotPeriodic () {

    }
    public void teleopPeriodic() {
        arm.setVolts(10);
    }
    public void disabledPeriodic() {

    }
    public void teleopInit() {

    }
    public void autonomousInit() {

    }
    public void autonomousPeriodic() {

    }
}