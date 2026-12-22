package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.util.TelemetryData;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;

/**
 * Red, NO SHOOTING: same route as iHaveLessProblemsRed, but only the intake runs.
 * start -> shootFront -> grab garden -> shootBack -> grab flower -> shootBack -> park.
 * The shooter hardware is never touched.
 */
@Autonomous(name = "iHaveLessProblemsRed (intake only)", group = "Red")
public class iHaveLessProblemsRedIntakeOnly extends CommandOpMode {
    private Follower follower;
    private Intake intake;
    private TelemetryData telemetryData;

    // Poses (headings in degrees) - keep in sync with iHaveLessProblemsRed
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

    @Override
    public void initialize() {
        super.reset();

        follower = Constants.createFollower(hardwareMap);
        intake = new Intake(hardwareMap);
        register(intake);
        telemetryData = new TelemetryData(telemetry);

        follower.setPose(start);

        SequentialCommandGroup autonomousSequence = new SequentialCommandGroup(
                // 1. Drive to the front shooting spot (no shot)
                new FollowPathCommand(follower, toShootFront),

                // 2. Grab the garden
                runIntake(),
                new FollowPathCommand(follower, toGarden),

                // 3. Drive to the back shooting spot (no shot)
                stopIntake(),
                new FollowPathCommand(follower, toShootBack),

                // 4. Grab the flower
                runIntake(),
                new FollowPathCommand(follower, toFlower),

                // 5. Back to the shooting spot (no shot)
                stopIntake(),
                new FollowPathCommand(follower, flowerToShoot),

                // 6. Park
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
        telemetryData.update();
    }
}
