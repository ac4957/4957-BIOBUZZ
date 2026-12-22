package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

/**
 * A single POLLEN launcher (flywheel + optional turret + optional hood), for robots / OpModes that only
 * use one shooter. Geometry (height, offset, turret zero, hood range, speed limits) comes from
 * ShotCalculator.POLLEN_LAUNCHER.
 * Hardware config names:
 *   flywheel: "pollenMotor"   (required)
 *   turret:   "pollenTurret"  (optional)
 *   hood:     "pollenHood"    (optional)
 * Uses the same hardware names as Shooter, so don't create both in the same OpMode.
 */
public class PollenShooter extends SubsystemBase {

    private static final ShotCalculator.Ball BALL = ShotCalculator.Ball.POLLEN;

    private final MotorEx flywheel;
    private final MotorEx turret;   // null if not configured
    private final Servo hood;       // null if not configured
    private final Follower follower;

    private boolean turretActive = false;
    private double targetTicksPerSec = 0;
    private boolean lastShotPossible = false;
    private ShotCalculator.Shot lastShot = null;

    private double targetX = 0;      // TODO: real goal location
    private double targetY = 66.5;
    /** Field direction the hive opening faces (radians, 0 = +X, CCW +). Double.NaN = ignore. PLACEHOLDER. */
    private double targetFacingRad = 0;

    /** When true, periodic() re-aims the turret/hood and re-sets the flywheel speed every loop. */
    private boolean tracking = false;

    // ===================== TUNE THESE (all PLACEHOLDERS) =====================
    /** Turret encoder ticks per radian of turret rotation (motor ticks/rev * gear ratio / 2pi). */
    public static double TURRET_TICKS_PER_RADIAN = 1000.0;
    /** Turret P gain: power per tick of error. */
    public static double TURRET_KP = 0.005;
    /** Turret is "at target" within this many ticks. */
    public static double TURRET_TOLERANCE_TICKS = 10;
    /** Max power the turret may use. */
    public static double TURRET_MAX_POWER = 0.6;
    /** Furthest the turret may turn from its zero, either way (radians). Shots needing more are skipped. */
    public static double TURRET_MAX_ANGLE_RAD = Math.PI;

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

    public PollenShooter(HardwareMap hardwareMap) {
        this(hardwareMap, null);
    }

    public PollenShooter(HardwareMap hardwareMap, Follower follower) {
        this.follower = follower;

        flywheel = new MotorEx(hardwareMap, "pollenMotor");
        // setVelocity() uses the hub's built-in velocity PID, which needs RUN_USING_ENCODER
        flywheel.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        turret = initTurret(hardwareMap, "pollenTurret");
        hood = initServo(hardwareMap, "pollenHood");
    }

    /** Turret must start at its zero (pointing backward for the pollen launcher). */
    private static MotorEx initTurret(HardwareMap hardwareMap, String name) {
        try {
            MotorEx t = new MotorEx(hardwareMap, name);
            t.resetEncoder();
            t.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
            t.setRunMode(Motor.RunMode.PositionControl);
            t.setPositionCoefficient(TURRET_KP);
            t.setPositionTolerance(TURRET_TOLERANCE_TICKS);
            return t;
        } catch (Exception e) {
            return null;
        }
    }

    private static Servo initServo(HardwareMap hardwareMap, String name) {
        try {
            return hardwareMap.get(Servo.class, name);
        } catch (Exception e) {
            return null;
        }
    }

    @Override
    public void periodic() {
        if (tracking) {
            shoot();
        }
        // MotorEx position control only recalculates when set() is called, so drive it every loop.
        if (turret != null && turretActive) {
            if (turret.atTargetPosition()) {
                turret.stopMotor();
            } else {
                turret.set(TURRET_MAX_POWER);
            }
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

    /** Keep aiming and spinning up every loop until stopTracking() or stop(). */
    public void startTracking() {
        tracking = true;
    }

    public void stopTracking() {
        tracking = false;
    }

    public boolean isTracking() {
        return tracking;
    }

    // ----- status -----

    public boolean lastShotPossible() {
        return lastShotPossible;
    }

    /** The last calculated shot (null before the first shot), for telemetry. */
    public ShotCalculator.Shot lastShot() {
        return lastShot;
    }

    public boolean turretAtTarget() {
        return turret == null || turret.atTargetPosition();
    }

    public boolean flywheelAtSpeed() {
        return targetTicksPerSec > 0
                && Math.abs(flywheel.getVelocity() - targetTicksPerSec) <= FLYWHEEL_TOLERANCE_TICKS_PER_SEC;
    }

    public boolean readyToFire() {
        return lastShotPossible() && turretAtTarget() && flywheelAtSpeed();
    }

    // ----- shooting -----

    /** Calculates the shot from the current pose and aims + spins up the launcher. */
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
        applyShot(shot);
    }

    private void applyShot(ShotCalculator.Shot shot) {
        lastShot = shot;
        lastShotPossible = shot != null && shot.possible
                && Math.abs(shot.turretRad) <= TURRET_MAX_ANGLE_RAD;
        if (!lastShotPossible) {
            // Can't make this shot from here: leave turret/hood where they are and stop the flywheel
            targetTicksPerSec = 0;
            flywheel.setVelocity(0);
            return;
        }

        if (hood != null) {
            hood.setPosition(ShotCalculator.hoodDegToServo(ShotCalculator.launcherFor(BALL), shot.hoodDeg));
        }

        if (turret != null) {
            turret.setTargetPosition((int) Math.round(shot.turretRad * TURRET_TICKS_PER_RADIAN));
            turretActive = true;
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

    /** Stops tracking, the flywheel and the turret. */
    public void stop() {
        tracking = false;
        targetTicksPerSec = 0;
        flywheel.setVelocity(0);
        turretActive = false;
        if (turret != null) turret.stopMotor();
    }
}
