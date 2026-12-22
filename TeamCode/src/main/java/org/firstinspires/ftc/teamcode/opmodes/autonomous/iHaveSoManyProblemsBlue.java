package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.util.TelemetryData;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShotCalculator;

@Autonomous
public class iHaveSoManyProblemsBlue extends CommandOpMode {
    private Follower follower;
    //private Intake intake;
    //private Shooter shooter;
    private TelemetryData telemetryData;

    // Poses (headings in degrees)
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(56, 8, 90);
    private final Pose pickupGardenPose = p.of(8, 8, 180);
    private final Pose pickup2Pose = p.of(15, 47, 180);
    private final Pose pickup3Pose = p.of(8, 47, 180);
    private final Pose parkPose = p.of(68, 96, -90);

    // Paths
    private Path grabGarden, grabPickup1, grabPickup3, park;

    public void buildPaths() {
        grabGarden = line(startPose, pickupGardenPose)
                .linear(startPose, pickupGardenPose);

        grabPickup1 = line(pickupGardenPose, pickup2Pose)
                .linear(pickupGardenPose, pickup2Pose);

        grabPickup3 = line(pickup2Pose, pickup3Pose)
                .linear(pickup2Pose, pickup3Pose);

        park = curve(
                pickup3Pose,
                p.of(68, 110, 0), // Control point
                parkPose
        ).linear(pickup3Pose, parkPose);
    }

    /*private InstantCommand runIntake() {
        return new InstantCommand(() -> intake.takeIn());
    }

    private InstantCommand reverseIntake() {
        return new InstantCommand(() -> intake.takeOut());
    }

    private InstantCommand stopIntake() {
        return new InstantCommand(() -> intake.stop());
    }

    private InstantCommand park() {
        return new InstantCommand(() -> {
            //shooter.stop();
            //intake.stop();
        });
    }*/

    @Override
    public void initialize() {
        super.reset();

        // Initialize follower and subsystems
        follower = Constants.createFollower(hardwareMap);
        //intake = new Intake(hardwareMap);
        //shooter = new Shooter(hardwareMap, follower);
        telemetryData = new TelemetryData(telemetry);

        follower.setPose(startPose);
        buildPaths();

        // Create the autonomous command sequence
        SequentialCommandGroup autonomousSequence = new SequentialCommandGroup(
                // Shooters aim + spin up and the intake runs for the whole auto; park() stops both.
                //new InstantCommand(shooter::startTracking),
                //runIntake(),

                // Drive the pickups
                new FollowPathCommand(follower, grabGarden),
                new FollowPathCommand(follower, grabPickup1).setGlobalMaxPower(0.5), // Limits this and all future paths (of this follower)
                // to 50% of max speed, unless a custom maxPower is given
                new FollowPathCommand(follower, grabPickup3),

                // Park
                new FollowPathCommand(follower, park, false) // park with holdEnd false
                //park()
        );

        // Schedule the autonomous sequence
        schedule(autonomousSequence);
    }

    @Override
    public void run() {
        super.run();

        // The follower needs to be updated every loop
        follower.update();

        telemetryData.addData("X", follower.pose().x());
        telemetryData.addData("Y", follower.pose().y());
        telemetryData.addData("Heading", follower.pose().heading());
        //telemetryData.addData("Nectar ready", shooter.readyToFire(ShotCalculator.Ball.NECTAR));
        //telemetryData.addData("Pollen ready", shooter.readyToFire(ShotCalculator.Ball.POLLEN));
        telemetryData.update();
    }
}
