package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.util.TelemetryData;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.FixedShooter;

/**
 * Red, NO TURRET: shoot preloads -> grab garden -> shoot -> grab flower -> shoot -> park.
 * The shooter is fixed to the robot, so at each shooting spot the ROBOT turns in place to face the
 * goal, waits until it's aimed and the flywheel is at speed, then the intake feeds the balls in.
 * The flywheel/hood track the goal the whole time so they're already spun up when the robot arrives.
 */
@Autonomous(name = "iDontHaveAnyProblemsBlue", group = "Blue")
public class iDontHaveAnyProblemsBlue extends CommandOpMode {
    private Follower follower;
    private Intake intake;
    private FixedShooter shooter;
    private TelemetryData telemetryData;

    // ===================== TUNE THESE =====================
    /** Goal position (same as ManualMakeSureToPray). TODO: confirm. */
    private static final double TARGET_X = 68.0;
    private static final double TARGET_Y = 66.5;
    /** Field direction the hive opening faces (radians). NaN = no behind-the-opening adjustment. TODO */
    private static final double TARGET_FACING_RAD = Double.NaN;
    /** Max time to wait for the robot to turn + the flywheel to be ready before feeding anyway. */
    private static final long READY_TIMEOUT_MS = 2000;
    /** How long the intake runs to push all the held balls into the shooter. */
    private static final long FEED_MS = 1500;
    // ======================================================

    // Poses (headings in degrees)
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose start      = p.of(56, 8, 90);
    private final Pose shootFront = p.of(58, 22, 90);
    private final Pose gardenCtrl = p.of(30, 24, 180);
    private final Pose gardenLine = p.of(9, 24, 270);
    private final Pose garden     = p.of(9, 11, 270);
    private final Pose lane       = p.of(27, 45, 270);
    private final Pose backCtrl   = p.of(27, 119.5, 270);
    private final Pose shootBack  = p.of(58, 119.5, 270);
    private final Pose flowerLine = p.of(46.7, 119.5, 90);
    private final Pose flower     = p.of(46.7, 125.5, 90);
    private final Pose park       = p.of(12, 107, 270);

    // Paths
    private final Path toShootFront = line(start, shootFront).constant(start);
    private final Path toGarden = path(
            curve(shootFront, gardenCtrl, gardenLine).linear(shootFront, gardenLine),
            line(gardenLine, garden).constant(garden));
    private final Path toShootBack = path(
            line(garden, lane).constant(garden),
            curve(lane, backCtrl, shootBack).constant(shootBack));
    private final Path toFlower = path(
            line(shootBack, flowerLine).linear(shootBack, flowerLine),
            line(flowerLine, flower).constant(flower));
    private final Path flowerToShoot = path(
            line(flower, flowerLine).constant(flower),
            line(flowerLine, shootBack).linear(flowerLine, shootBack));
    private final Path toPark = line(shootBack, park).constant(park);

    private InstantCommand runIntake() {
        return new InstantCommand(() -> intake.takeIn());
    }

    private InstantCommand stopIntake() {
        return new InstantCommand(() -> intake.stop());
    }

    /** Turn the robot in place so the fixed shooter faces the goal. */
    private InstantCommand faceGoal() {
        return new InstantCommand(() -> {
            shooter.shoot(); // make sure the aim heading is up to date for this spot
            double aim = shooter.robotHeadingToAim();
            if (!Double.isNaN(aim)) {
                follower.hold(p.of(follower.pose().x(), follower.pose().y(), Math.toDegrees(aim)));
            }
        });
    }

    /** Turn to face the goal, wait until aimed and up to speed (or timeout), then feed the balls in. */
    private Command shootBalls() {
        return new SequentialCommandGroup(
                faceGoal(),
                new WaitUntilCommand(() -> shooter.readyToFire()).withTimeout(READY_TIMEOUT_MS),
                runIntake(),
                new WaitCommand(FEED_MS),
                stopIntake()
        );
    }

    private InstantCommand stopAll() {
        return new InstantCommand(() -> {
            shooter.stop();
            intake.stop();
        });
    }

    @Override
    public void initialize() {
        super.reset();

        follower = Constants.createFollower(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new FixedShooter(hardwareMap, follower);
        register(intake, shooter);
        telemetryData = new TelemetryData(telemetry);

        follower.setPose(start);
        shooter.setTarget(TARGET_X, TARGET_Y, TARGET_FACING_RAD);

        SequentialCommandGroup autonomousSequence = new SequentialCommandGroup(
                // Keep the hood and flywheel set for the goal for the whole auto
                new InstantCommand(() -> shooter.startTracking()),

                // 1. Shoot preloads
                new FollowPathCommand(follower, toShootFront),
                shootBalls(),

                // 2. Grab the garden
                runIntake(),
                new FollowPathCommand(follower, toGarden),

                // 3. Drive to the back spot and shoot
                stopIntake(),
                new FollowPathCommand(follower, toShootBack),
                shootBalls(),

                // 4. Grab the flower
                runIntake(),
                new FollowPathCommand(follower, toFlower),

                // 5. Back to the shooting spot and shoot
                stopIntake(),
                new FollowPathCommand(follower, flowerToShoot),
                shootBalls(),

                // 6. Park
                stopAll(),
                new FollowPathCommand(follower, toPark)
        );

        schedule(autonomousSequence);
    }

    @Override
    public void run() {
        super.run();

        // The follower needs to be updated every loop
        follower.update();

        telemetryData.addData("X", follower.pose().x());
        telemetryData.addData("Y", follower.pose().y());
        telemetryData.addData("Heading (deg)", Math.toDegrees(follower.pose().heading()));
        telemetryData.addData("Shot possible", shooter.lastShotPossible());
        telemetryData.addData("Heading error (deg)", Math.toDegrees(shooter.headingError()));
        telemetryData.addData("Aimed", shooter.aimedAtTarget());
        telemetryData.addData("Flywheel target (ticks/s)", shooter.getTargetVelocity());
        telemetryData.addData("Flywheel velocity (ticks/s)", shooter.getVelocity());
        telemetryData.addData("Flywheel at speed", shooter.flywheelAtSpeed());
        telemetryData.addData("Ready to fire", shooter.readyToFire());
        telemetryData.update();
    }
}
