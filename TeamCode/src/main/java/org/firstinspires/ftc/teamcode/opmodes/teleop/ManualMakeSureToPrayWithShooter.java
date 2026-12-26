package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.FixedShooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShotCalculator;

/**
 * Driving goes through the Pedro follower (not the Drive subsystem), because the follower owns the same
 * drive motors and would otherwise stop them every loop.
 */
@TeleOp(name = "ManualMakeSureToPrayWithShooter", group = "Competition")
public class ManualMakeSureToPrayWithShooter extends CommandOpMode {
    private Intake intake;
    private FixedShooter shooter;

    // Goal location for the shot calculator (same as the autos)
    private static final double TARGET_X = 68.0;
    private static final double TARGET_Y = 66.5;
    private Follower follower;
    private GamepadEx gamepadOne;

    @Override
    public void initialize() {
        super.reset();

        gamepadOne = new GamepadEx(gamepad1);
        intake = new Intake(hardwareMap);

        // The follower is required for driving, so let it throw if the drivetrain/pinpoint config is wrong.
        follower = Constants.createFollower(hardwareMap);
        shooter = new FixedShooter(hardwareMap, follower);
        shooter.setTarget(TARGET_X, TARGET_Y, Double.NaN);
        register(intake, shooter); // shooter.periodic() runs the flywheel PIDF every loop

        // Intake controls (DPAD)
        new GamepadButton(gamepadOne, GamepadKeys.Button.DPAD_UP)
                .whenPressed(new InstantCommand(intake::takeIn));

        new GamepadButton(gamepadOne, GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(new InstantCommand(intake::takeOut));

        new GamepadButton(gamepadOne, GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(new InstantCommand(intake::stop));

        // Shooter controls
        // Right Bumper: keep the flywheel/hood at the shot calculator's speed for the current pose
        // (the robot has to be turned to face the goal; see "Turn to aim" in telemetry)
        new GamepadButton(gamepadOne, GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(new InstantCommand(shooter::startTracking, shooter));

        // X Button: Stop the flywheel
        new GamepadButton(gamepadOne, GamepadKeys.Button.X)
                .whenPressed(new InstantCommand(shooter::stop, shooter));
    }

    @Override
    public void run() {
        super.run();

        // Read the sticks every loop, then let the follower apply them
        follower.manual(ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        ));
        follower.update();

        addShooterTelemetry();
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading (deg)", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    private void addShooterTelemetry() {
        telemetry.addLine("--- Shooter ---");
        telemetry.addData("Tracking", shooter.isTracking());
        telemetry.addData("Shot possible", shooter.lastShotPossible());
        telemetry.addData("Turn to aim (deg)", "%.1f", Math.toDegrees(shooter.headingError()));
        telemetry.addData("Aimed", shooter.aimedAtTarget());
        telemetry.addData("Flywheel target (ticks/s)", "%.0f", shooter.getTargetVelocity());
        telemetry.addData("Flywheel velocity (ticks/s)", "%.0f", shooter.getVelocity());
        telemetry.addData("Flywheel at speed", shooter.flywheelAtSpeed());
        telemetry.addData("Ready to fire", shooter.readyToFire());
        ShotCalculator.Shot shot = shooter.lastShot();
        if (shot != null) {
            telemetry.addData("Hood (deg)", "%.1f", shot.hoodDeg);
            telemetry.addData("Entry angle (deg)", "%.1f", shot.entryDeg);
            telemetry.addData("Behind opening (0-1)", "%.2f", shot.behind);
            telemetry.addData("Flight time (s)", "%.2f", shot.flightTime);
            telemetry.addData("Aim point", "(%.1f, %.1f)", shot.aimX, shot.aimY);
        }
    }
}
