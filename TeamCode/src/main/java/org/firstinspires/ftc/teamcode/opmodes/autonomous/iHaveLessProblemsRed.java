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
import org.firstinspires.ftc.teamcode.subsystems.shooter.PollenShooter;

/**
 * Red: shoot preloads -> grab garden -> shoot -> grab flower -> shoot -> park.
 * The shooter tracks the goal the whole time (turret/hood/flywheel follow the robot), so at each
 * shooting spot it only has to wait until it's ready, then the intake feeds the balls in.
 */
@Autonomous(name = "iHaveLessProblemsRed", group = "Red")
public class iHaveLessProblemsRed extends CommandOpMode {
    private Follower follower;
    private Intake intake;
    private PollenShooter shooter;
    private TelemetryData telemetryData;

    // ===================== TUNE THESE =====================
    /** Goal position (same as ManualMakeSureToPray). TODO: confirm. */
    private static final double TARGET_X = 68.0;
    private static final double TARGET_Y = 66.5;
    /** Field direction the hive opening faces (radians). NaN = no behind-the-opening adjustment. TODO */
    private static final double TARGET_FACING_RAD = Double.NaN;
    /** Max time to wait for the turret + flywheel to be ready before feeding anyway. */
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

    /** Wait until the shooter is aimed and up to speed (or timeout), then feed the balls in. */
    private Command shootBalls() {
        return new SequentialCommandGroup(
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
        shooter = new PollenShooter(hardwareMap, follower);
        register(intake, shooter);
        telemetryData = new TelemetryData(telemetry);

        follower.setPose(start);
        shooter.setTarget(TARGET_X, TARGET_Y, TARGET_FACING_RAD);

        SequentialCommandGroup autonomousSequence = new SequentialCommandGroup(
                // Keep the turret, hood and flywheel aimed at the goal for the whole auto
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
        telemetryData.addData("Turret on target", shooter.turretAtTarget());
        telemetryData.addData("Flywheel at speed", shooter.flywheelAtSpeed());
        telemetryData.addData("Ready to fire", shooter.readyToFire());
        telemetryData.update();
    }
}
