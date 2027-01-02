package first.robot;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import first.robot.generated.TunerConstants;
import first.robot.subsystems.CommandSwerveDrivetrain;
import first.robot.subsystems.CommandSwerveDrivetrain.SysIdTarget;
import first.robot.subsystems.Index.Index;
import first.robot.subsystems.Index.IndexIOBlank;
import first.robot.subsystems.Index.IndexIOReal;
import first.robot.subsystems.Index.IndexIOSim;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.RunCommand;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import first.robot.Robot.Mode;

public class RobotContainer {
        private double MaxSpeed = 1.0
            * TunerConstants.kSpeedAt12Volts.in(
                MetersPerSecond); // kSpeedAt12Volts desired top speed
        private double MaxAngularRate = RotationsPerSecond.of(0.75).in(
            RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

        /* Setting up bindings for necessary control of the swerve drive platform */
        private final SwerveRequest.FieldCentric drive =
            new SwerveRequest.FieldCentric().withDriveRequestType(
                DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
        private final SwerveRequest.ApplyFieldVelocity autoDrive =
            new SwerveRequest.ApplyFieldVelocity()
                .withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective)
                .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
        private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
        private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

        private final SwerveTelemetry logger = new SwerveTelemetry(MaxSpeed);

        private final CommandXboxController joystick = new CommandXboxController(0);

        public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

        public final Index index;

        public RobotContainer() {
                drivetrain.registerTelemetry(logger::telemeterize);
                switch (Robot.getMode()) {
                        case Mode.REAL:
                                index = Index.getInstance(new IndexIOReal());
                                break;
                        case Mode.SIM:
                                index = Index.getInstance(
                                    new IndexIOSim(DCMotor.getKrakenX60Foc(1), 1.0, 0.005, false));
                                break;
                        case Mode.REPLAY:
                                index = Index.getInstance(new IndexIOBlank());
                                break;
                        default:
                            index = null; // Impossible state
                }
                configureBindings();
        }

        private void configureBindings() {
                // Note that X is defined as forward according to WPILib convention,
                // and Y is defined as to the left according to WPILib convention.
                drivetrain.setDefaultCommand(
                    // Drivetrain will execute this command periodically
                    drivetrain.applyRequest(
                        ()
                            -> drive
                                .withVelocityX(-joystick.getLeftY()
                                    * MaxSpeed) // Drive forward with negative Y (forward)
                                .withVelocityY(-joystick.getLeftX()
                                    * MaxSpeed) // Drive left with negative X (left)
                                .withRotationalRate(-joystick.getRightX()
                                    * MaxAngularRate) // Drive counterclockwise with negative X
                                                      // (left)
                        ));

                // Idle while the robot is disabled. This ensures the configured
                // neutral mode is applied to the drive motors while disabled.
                final var idle = new SwerveRequest.Idle();
                RobotModeTriggers.disabled().whileTrue(
                    drivetrain.applyRequest(() -> idle).ignoringDisable(true));

                joystick.a().whileTrue(drivetrain.applyRequest(() -> brake));
                joystick.b().whileTrue(
                    drivetrain.applyRequest(()
                                                -> point.withModuleDirection(new Rotation2d(
                                                    -joystick.getLeftY(), -joystick.getLeftX()))));

                // Run SysId routines when holding back (view)/start (menu) and X/Y.
                // Note that each routine should be run exactly once in a single log.
                final var sysIdTarget = SysIdTarget.Translation;
                joystick.view()
                    .and(joystick.y())
                    .whileTrue(drivetrain.sysIdDynamic(sysIdTarget, Direction.FORWARD));
                joystick.view()
                    .and(joystick.x())
                    .whileTrue(drivetrain.sysIdDynamic(sysIdTarget, Direction.REVERSE));
                joystick.menu()
                    .and(joystick.y())
                    .whileTrue(drivetrain.sysIdQuasistatic(sysIdTarget, Direction.FORWARD));
                joystick.menu()
                    .and(joystick.x())
                    .whileTrue(drivetrain.sysIdQuasistatic(sysIdTarget, Direction.REVERSE));

                // Reset the field-centric heading on left bumper press.
                joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));
                index.setDefaultCommand(new RunCommand(()->index.setVolts(Volts.of(6.0)), index));
        }

        public Command getAutonomousCommand() {
                // Simple drive forward auton
                final var idle = new SwerveRequest.Idle();
                return Commands.sequence(
                    // Reset our field centric heading to match the robot
                    // facing away from our alliance station wall (0 deg).
                    drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.ZERO)),
                    // Then slowly drive forward (away from us) for 2 seconds.
                    drivetrain
                        .applyRequest(
                            () -> autoDrive.withVelocity(new ChassisVelocities(1.0, 0.0, 0.0)))
                        .withTimeout(2.0),
                    // Finally idle for the rest of auton
                    drivetrain.applyRequest(() -> idle));
        }
}
