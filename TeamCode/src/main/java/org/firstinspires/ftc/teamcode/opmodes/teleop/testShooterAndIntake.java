package org.firstinspires.ftc.teamcode.opmodes.teleop;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.FixedShooter;

/**
 * Flywheel PIDF tuning + intake test. Uses the same FixedShooter/FlywheelPIDF as the autos and teleops,
 * so gains tuned here are the gains everything uses.
 *   Hold D-pad down: flywheel runs at TEST_TARGET_TICKS_PER_SEC (PIDF).
 *   Right/left bumper: target +/- 100 ticks/s.
 *   Square / Circle / Triangle: intake in / out / stop.   Right stick Y: roller.
 * In FTC Dashboard, graph "target" and "velocity" and edit FlywheelPIDF's gains live.
 */
@Config
@TeleOp(name = "testShooterAndIntake", group = "Testing")
public class testShooterAndIntake extends CommandOpMode {
    public static double TEST_TARGET_TICKS_PER_SEC = 1500;

    private Intake intake;
    private FixedShooter shooter;
    private MotorEx motor;
    private GamepadEx gamepadOne;

    @Override
    public void initialize() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        intake = new Intake(hardwareMap);
        shooter = new FixedShooter(hardwareMap, null); // no follower: fixed speed only, no shot calculator
        register(intake, shooter); // shooter.periodic() runs the PIDF
        motor = new MotorEx(hardwareMap, "roller");
        gamepadOne = new GamepadEx(gamepad1);

        new GamepadButton(gamepadOne, GamepadKeys.Button.SQUARE)
                .whenPressed(new InstantCommand(intake::takeIn));

        new GamepadButton(gamepadOne, GamepadKeys.Button.CIRCLE)
                .whenPressed(new InstantCommand(intake::takeOut));

        new GamepadButton(gamepadOne, GamepadKeys.Button.TRIANGLE)
                .whenPressed(new InstantCommand(intake::stop));

        new GamepadButton(gamepadOne, GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(new InstantCommand(() -> TEST_TARGET_TICKS_PER_SEC += 100));

        new GamepadButton(gamepadOne, GamepadKeys.Button.LEFT_BUMPER)
                .whenPressed(new InstantCommand(() ->
                        TEST_TARGET_TICKS_PER_SEC = Math.max(0, TEST_TARGET_TICKS_PER_SEC - 100)));
    }

    @Override
    public void run(){
        super.run(); // runs the CommandScheduler: buttons + shooter.periodic() (the PIDF)

        if (gamepadOne.isDown(GamepadKeys.Button.DPAD_DOWN)) {
            shooter.setTargetVelocity(TEST_TARGET_TICKS_PER_SEC);
        } else {
            shooter.setTargetVelocity(0);
        }

        motor.set(gamepadOne.getRightY());

        telemetry.addData("target", shooter.getTargetVelocity());
        telemetry.addData("velocity", shooter.getVelocity());
        telemetry.addData("error", shooter.getTargetVelocity() - shooter.getVelocity());
        telemetry.addData("power", shooter.getPower());
        telemetry.addData("at speed", shooter.flywheelAtSpeed());
        telemetry.addData("test target (bumpers +/-100)", TEST_TARGET_TICKS_PER_SEC);
        telemetry.update();
    }
}
