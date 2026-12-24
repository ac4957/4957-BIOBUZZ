package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

/**
 * One POLLEN shooter with NO turret: it is fixed to the robot, so the whole ROBOT turns to aim.
 * Flywheel speed and hood angle still come from ShotCalculator (POLLEN_LAUNCHER geometry).
 *
 * Use robotHeadingToAim() to get the field heading the robot should turn to (e.g. follower.hold(...)),
 * and readyToFire() goes true once the robot is facing that heading and the flywheel is at speed.
 *
 * Hardware config names:
 *   flywheel: "pollenMotor"  (required)
 *   hood:     "pollenHood"   (optional)
 * Uses the same names as Shooter / PollenShooter, so only create one of them per OpMode.
 */
public class FixedShooter extends SubsystemBase {

    private static final ShotCalculator.Ball BALL = ShotCalculator.Ball.POLLEN;

    private final MotorEx flywheel;
    private final Servo hood;       // null if not configured
    private final Follower follower;

    private double targetTicksPerSec = 0;
    private boolean lastShotPossible = false;
    private ShotCalculator.Shot lastShot = null;

    private double targetX = 0;      // TODO: real goal location
    private double targetY = 66.5;
    /** Field direction the hive opening faces (radians, 0 = +X, CCW +). Double.NaN = ignore. */
    private double targetFacingRad = Double.NaN;

    /** When true, periodic() recalculates the shot and re-sets the hood/flywheel every loop. */
    private boolean tracking = false;

    // ===================== TUNE THESE (all PLACEHOLDERS) =====================
    /** Which way the shooter fires relative to the robot's front (0 = out the front, Math.PI = out the back). */
    public static double SHOOTER_DIRECTION_RAD = 0.0;
    /** Robot heading must be within this of the aim heading to fire (radians). */
    public static double HEADING_TOLERANCE_RAD = Math.toRadians(2);

    /** Flywheel diameter in inches. */
    public static double FLYWHEEL_DIAMETER_IN = 4.0;
    /** Encoder ticks per flywheel revolution (28 for a bare goBILDA/REV motor at 1:1). */
    public static double FLYWHEEL_TICKS_PER_REV = 28.0;
    /** Ball exit speed / wheel surface speed. Usually ~0.4-0.6; measure it. */
    public static double LAUNCH_EFFICIENCY = 0.5;
    /** Lead shots for the robot's velocity (shoot while moving). */
    public static boolean LEAD_MOVING_SHOTS = true;
    /** Flywheel counts as "at speed" within this many ticks/s of its target. */
    public static double FLYWHEEL_TOLERANCE_TICKS_PER_SEC = 50;
    // =========================================================================

    public FixedShooter(HardwareMap hardwareMap, Follower follower) {
        this.follower = follower;

        flywheel = new MotorEx(hardwareMap, "pollenMotor");
        // setVelocity() uses the hub's built-in velocity PID, which needs RUN_USING_ENCODER
        flywheel.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        Servo h;
        try {
            h = hardwareMap.get(Servo.class, "pollenHood");
        } catch (Exception e) {
            h = null;
        }
        hood = h;
    }

    @Override
    public void periodic() {
        if (tracking) {
            shoot();
        }
    }

    // ----- target -----

    public void setTarget(double x, double y) {
        targetX = x;
        targetY = y;
    }

    /** Goal position plus the field direction its opening faces (radians; Double.NaN = ignore). */
    public void setTarget(double x, double y, double openingFacingRad) {
        setTarget(x, y);
        targetFacingRad = openingFacingRad;
    }

    public void setTargetFacing(double openingFacingRad) {
        targetFacingRad = openingFacingRad;
    }

    // ----- tracking -----

    /** Keep recalculating and spinning up every loop until stopTracking() or stop(). */
    public void startTracking() {
        tracking = true;
    }

    public void stopTracking() {
        tracking = false;
    }

    public boolean isTracking() {
        return tracking;
    }

    // ----- aiming -----

    /**
     * Field heading (radians) the ROBOT should face so the shooter points at the target.
     * NaN before the first shot is calculated.
     */
    public double robotHeadingToAim() {
        if (lastShot == null) return Double.NaN;
        return wrap(lastShot.headingRad - SHOOTER_DIRECTION_RAD);
    }

    /** How far the robot still has to turn to aim (radians, CCW +). NaN before the first shot. */
    public double headingError() {
        double aim = robotHeadingToAim();
        if (Double.isNaN(aim) || follower == null || follower.pose() == null) return Double.NaN;
        return wrap(aim - follower.pose().heading());
    }

    /** True when the robot is facing the aim heading. */
    public boolean aimedAtTarget() {
        double err = headingError();
        return !Double.isNaN(err) && Math.abs(err) <= HEADING_TOLERANCE_RAD;
    }

    // ----- status -----

    public boolean lastShotPossible() {
        return lastShotPossible;
    }

    /** The last calculated shot (null before the first shot), for telemetry. */
    public ShotCalculator.Shot lastShot() {
        return lastShot;
    }

    public boolean flywheelAtSpeed() {
        return targetTicksPerSec > 0
                && Math.abs(flywheel.getVelocity() - targetTicksPerSec) <= FLYWHEEL_TOLERANCE_TICKS_PER_SEC;
    }

    /** Shot possible, robot facing the target and flywheel at speed. */
    public boolean readyToFire() {
        return lastShotPossible() && aimedAtTarget() && flywheelAtSpeed();
    }

    // ----- shooting -----

    /** Calculates the shot from the current pose, sets the hood and spins up the flywheel. */
    public void shoot() {
        if (follower == null || follower.pose() == null) {
            lastShotPossible = false;
            return;
        }
        Velocity vel = LEAD_MOVING_SHOTS ? follower.velocity() : null;
        double vx = vel != null ? vel.vx : 0;
        double vy = vel != null ? vel.vy : 0;
        double omega = vel != null ? vel.omega : 0;

        ShotCalculator.Shot shot = ShotCalculator.calculate(
                follower.pose().x(), follower.pose().y(), follower.pose().heading(),
                vx, vy, omega,
                targetX, targetY, targetFacingRad, BALL
        );

        lastShot = shot;
        // No turret limit: the robot turns to aim, so keep the flywheel spinning while it turns.
        lastShotPossible = shot != null && shot.possible;
        if (!lastShotPossible) {
            targetTicksPerSec = 0;
            flywheel.setVelocity(0);
            return;
        }

        if (hood != null) {
            hood.setPosition(ShotCalculator.hoodDegToServo(ShotCalculator.launcherFor(BALL), shot.hoodDeg));
        }
        targetTicksPerSec = exitSpeedToTicksPerSec(shot.exitSpeed);
        flywheel.setVelocity(targetTicksPerSec);
    }

    /** Ball exit speed (in/s) -> flywheel encoder velocity (ticks/s). */
    public static double exitSpeedToTicksPerSec(double exitSpeedInPerSec) {
        double wheelSurfaceSpeed = exitSpeedInPerSec / LAUNCH_EFFICIENCY;
        double revsPerSec = wheelSurfaceSpeed / (Math.PI * FLYWHEEL_DIAMETER_IN);
        return revsPerSec * FLYWHEEL_TICKS_PER_REV;
    }

    /** Stops tracking and the flywheel. */
    public void stop() {
        tracking = false;
        targetTicksPerSec = 0;
        flywheel.setVelocity(0);
    }

    /** Wrap an angle to (-pi, pi]. */
    private static double wrap(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }
}
