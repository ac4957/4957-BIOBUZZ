package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.firstinspires.ftc.teamcode.subsystems.shooter.ShotCalculator.Ball.POLLEN;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.Drive;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.FixedShooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShotCalculator;

@TeleOp(name = "ManualMakeSureToPray", group = "Competition")
public class ManualMakeSureToPray extends CommandOpMode {
    private Intake intake;
    private Drive drive;
    private Follower follower;
    private FixedShooter shooter;
    private ShotCalculator.Shot currshot;
    private GamepadEx gamepadOne;
    // Goal location for the shot calculator. Keep in sync with Shooter's targetX/targetY.
    private static final double TARGET_X = 68.0;
    private static final double TARGET_Y = 66.5;

    @Override
    public void initialize() {

        follower = Constants.createFollower(hardwareMap);
        follower.setPose(PoseFactory.degrees().of(0, 0, -44.4)); // garden, front facing the goal
        shooter = new FixedShooter(hardwareMap, follower);
        shooter.setTarget(TARGET_X, TARGET_Y, Double.NaN);
        intake = new Intake(hardwareMap);
        gamepadOne = new GamepadEx(gamepad1);
        drive = new Drive(hardwareMap);
        register(intake, shooter, drive); // shooter.periodic() runs the flywheel PIDF every loop

        // Set the default command ONCE here (not every loop in run())
        drive.setDefaultCommand(new RunCommand(() -> {
            drive.move(
                    -gamepadOne.getLeftX(),
                    -gamepadOne.getLeftY(),
                    -gamepadOne.getRightX()
            );
        }, drive));

        // Right bumper: flywheel/hood follow the shot calculator. Left bumper: stop the flywheel.
        new GamepadButton(gamepadOne, GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(new InstantCommand(shooter::startTracking, shooter));

        new GamepadButton(gamepadOne, GamepadKeys.Button.LEFT_BUMPER)
                .whenPressed(new InstantCommand(shooter::stop, shooter));

        new GamepadButton(gamepadOne, GamepadKeys.Button.X)
                .whenPressed(new InstantCommand(intake::takeIn));

        new GamepadButton(gamepadOne, GamepadKeys.Button.Y)
                .whenPressed(new InstantCommand(intake::takeOut));

        new GamepadButton(gamepadOne, GamepadKeys.Button.B)
                .whenPressed(new InstantCommand(intake::stop));

    }
    @Override
    public void run(){
        super.run();
        telemetry.addLine("--- Shooter ---");
        telemetry.addData("Tracking", shooter.isTracking());
        telemetry.addData("Turn to aim (deg)", "%.1f", Math.toDegrees(shooter.headingError()));
        telemetry.addData("Flywheel target (ticks/s)", "%.0f", shooter.getTargetVelocity());
        telemetry.addData("Flywheel velocity (ticks/s)", "%.0f", shooter.getVelocity());
        telemetry.addData("Flywheel at speed", shooter.flywheelAtSpeed());
        telemetry.addData("Ready to fire", shooter.readyToFire());
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading (deg)", Math.toDegrees(follower.pose().heading()));

        // Run the shot calculator from the current pose (doesn't move anything, just reports)
        currshot = ShotCalculator.calculate(
                follower.pose().x(), follower.pose().y(), follower.pose().heading(),
                TARGET_X, TARGET_Y, POLLEN
        );
        telemetry.addLine("--- Shot (POLLEN) ---");
        telemetry.addData("Possible", currshot.possible);
        telemetry.addData("Distance (in)", "%.1f", currshot.distance);
        telemetry.addData("Aim heading (deg)", "%.1f", Math.toDegrees(currshot.headingRad));
        telemetry.addData("Turret turn (deg)", "%.1f", Math.toDegrees(currshot.turretRad));
        telemetry.addData("Hood (deg)", "%.1f", currshot.hoodDeg);
        telemetry.addData("Hood servo", "%.3f", ShotCalculator.hoodDegToServo(ShotCalculator.launcherFor(POLLEN), currshot.hoodDeg));
        telemetry.addData("Exit speed (in/s)", "%.1f", currshot.exitSpeed);
        telemetry.addData("Entry angle (deg)", "%.1f", currshot.entryDeg);
        telemetry.addData("Flywheel (ticks/s)", "%.0f", FixedShooter.exitSpeedToTicksPerSec(currshot.exitSpeed));

        telemetry.update();
    }
}
