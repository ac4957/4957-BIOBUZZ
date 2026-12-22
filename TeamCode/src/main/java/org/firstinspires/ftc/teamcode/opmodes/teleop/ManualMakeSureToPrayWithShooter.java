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
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShotCalculator;

/**
 * Driving goes through the Pedro follower (not the Drive subsystem), because the follower owns the same
 * drive motors and would otherwise stop them every loop.
 */
@TeleOp(name = "ManualMakeSureToPrayWithShooter", group = "Competition")
public class ManualMakeSureToPrayWithShooter extends CommandOpMode {
    private Intake intake;
    private Shooter shooter;
    private Follower follower;
    private GamepadEx gamepadOne;

    @Override
    public void initialize() {
        super.reset();

        gamepadOne = new GamepadEx(gamepad1);
        intake = new Intake(hardwareMap);

        // The follower is required for driving, so let it throw if the drivetrain/pinpoint config is wrong.
        follower = Constants.createFollower(hardwareMap);
        shooter = new Shooter(hardwareMap, follower);

        // Intake controls (DPAD)
        new GamepadButton(gamepadOne, GamepadKeys.Button.DPAD_UP)
                .whenPressed(new InstantCommand(intake::takeIn));

        new GamepadButton(gamepadOne, GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(new InstantCommand(intake::takeOut));

        new GamepadButton(gamepadOne, GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(new InstantCommand(intake::stop));

        // Shooter controls
        // Right Bumper: calculate both shots, aim both turrets/hoods and spin up both flywheels
        new GamepadButton(gamepadOne, GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(new InstantCommand(shooter::shoot, shooter));

        // X Button: Stop shooter motors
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

        addLauncherTelemetry(ShotCalculator.Ball.NECTAR, "Nectar (front)");
        addLauncherTelemetry(ShotCalculator.Ball.POLLEN, "Pollen (back)");
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading (deg)", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    private void addLauncherTelemetry(ShotCalculator.Ball ball, String label) {
        telemetry.addLine("--- " + label + " ---");
        telemetry.addData("Shot possible", shooter.lastShotPossible(ball));
        telemetry.addData("Turret at target", shooter.turretAtTarget(ball));
        telemetry.addData("Flywheel at speed", shooter.flywheelAtSpeed(ball));
        ShotCalculator.Shot shot = shooter.lastShot(ball);
        if (shot != null) {
            telemetry.addData("Turret (deg)", "%.1f", Math.toDegrees(shot.turretRad));
            telemetry.addData("Hood (deg)", "%.1f", shot.hoodDeg);
            telemetry.addData("Entry angle (deg)", "%.1f", shot.entryDeg);
            telemetry.addData("Behind opening (0-1)", "%.2f", shot.behind);
            telemetry.addData("Flight time (s)", "%.2f", shot.flightTime);
            telemetry.addData("Aim point", "(%.1f, %.1f)", shot.aimX, shot.aimY);
        }
    }
}
