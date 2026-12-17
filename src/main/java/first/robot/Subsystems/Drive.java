package first.robot.Subsystems;

import yams.commands2.config.SwerveDriveConfig;
import yams.commands2.swerve.SwerveDrive;

public class Drive extends SwerveDrive {
    public Drive() {
        super(new SwerveDriveConfig());
    }
}