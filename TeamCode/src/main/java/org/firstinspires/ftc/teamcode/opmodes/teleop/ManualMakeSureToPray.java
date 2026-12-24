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
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShotCalculator;

@TeleOp(name = "ManualMakeSureToPray", group = "Competition")
public class ManualMakeSureToPray extends CommandOpMode {
    private Intake intake;
    private Follower follower;
    //private Shooter shooter;
    private ShotCalculator.Shot currshot;
    private GamepadEx gamepadOne;
    // Goal location for the shot calculator. Keep in sync with Shooter's targetX/targetY.
    private static final double TARGET_X = 68.0;
    private static final double TARGET_Y = 66.5;

    @Override
    public void initialize() {

        follower = Constants.createFollower(hardwareMap);
        follower.setPose(PoseFactory.degrees().of(0, 0, -44.4)); // garden, front facing the goal
        //shooter = new Shooter(hardwareMap, follower);
        intake = new Intake(hardwareMap);
        register(intake);
        gamepadOne = new GamepadEx(gamepad1);

        new GamepadButton(gamepadOne, GamepadKeys.Button.DPAD_UP)
                .whenPressed(new InstantCommand(intake::takeIn));

        new GamepadButton(gamepadOne, GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(new InstantCommand(intake::takeOut));

        new GamepadButton(gamepadOne, GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(new InstantCommand(intake::stop));

    }
    @Override
    public void run(){
        super.run();
        // Robot-centric. (forward, strafe, turn) in Pedro's convention: strafe + = left, turn + = counter-clockwise.
        // Gamepad sticks are + for down/right, so all three are negated.
        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );
        follower.update();

        /*telemetry.addData("Pollen shot possible", shooter.lastShotPossible(POLLEN));
        telemetry.addData("Pollen turret at target", shooter.turretAtTarget(POLLEN));*/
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
        telemetry.addData("Flywheel (ticks/s)", "%.0f", Shooter.exitSpeedToTicksPerSec(currshot.exitSpeed));

        telemetry.update();
    }
}
