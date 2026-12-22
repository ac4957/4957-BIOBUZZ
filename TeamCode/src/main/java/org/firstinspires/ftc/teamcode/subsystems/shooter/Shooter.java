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
 * Two launchers on stacked turrets: NECTAR fires from the front launcher, POLLEN from the back one.
 * Balls are sorted PHYSICALLY into the right launcher, so the code never needs to know which ball is
 * loaded: shoot() / tracking aim and spin up BOTH launchers at once.
 * Each launcher has its own flywheel, turret motor and hood servo. Hardware config names:
 *   flywheels: "nectarMotor", "pollenMotor"           (required)
 *   turrets:   "nectarTurret", "pollenTurret"         (optional)
 *   hoods:     "nectarHood", "pollenHood"             (optional)
 * Launcher geometry (height, turret zero, hood range, speed limits) lives in ShotCalculator.
 */
public class Shooter extends SubsystemBase {

    /** Hardware and state for one launcher. */
    private static class LauncherUnit {
        final ShotCalculator.Ball ball;
        final MotorEx flywheel;
        final MotorEx turret;   // null if not configured
        final Servo hood;       // null if not configured
        boolean turretActive = false;
        double targetTicksPerSec = 0;
        boolean lastShotPossible = false;
        ShotCalculator.Shot lastShot = null;

        LauncherUnit(ShotCalculator.Ball ball, MotorEx flywheel, MotorEx turret, Servo hood) {
            this.ball = ball;
            this.flywheel = flywheel;
            this.turret = turret;
            this.hood = hood;
        }
    }

    private final LauncherUnit nectar;
    private final LauncherUnit pollen;
    private final Follower follower;

    private double targetX = 0;      // TODO: real goal location (LoopTimeTest uses 72, 72)
    private double targetY = 66.5;
    /**
     * Field direction the hive opening faces (radians, 0 = +X, counter-clockwise +). Shots from behind it
     * use a steeper arc. PLACEHOLDER: set to the real direction (and update it when the HIVE tips).
     * Double.NaN turns the behind-the-opening adjustment off.
     */
    private double targetFacingRad = 0;

    /** When true, periodic() re-aims both turrets/hoods and re-sets both flywheel speeds every loop. */
    private boolean tracking = false;

    // ===================== TUNE THESE (all PLACEHOLDERS) =====================
    /** Turret encoder ticks per radian of turret rotation (motor ticks/rev * gear ratio / 2pi). */
    public static double NECTAR_TURRET_TICKS_PER_RADIAN = 1000.0;
    public static double POLLEN_TURRET_TICKS_PER_RADIAN = 1000.0;
    /** Turret P gain: power per tick of error. Start small; raise until it's snappy without oscillating. */
    public static double TURRET_KP = 0.005;
    /** Turret is "at target" within this many ticks. */
    public static double TURRET_TOLERANCE_TICKS = 10;
    /** Max power a turret may use. */
    public static double TURRET_MAX_POWER = 0.6;
    /**
     * Furthest each turret may turn from its zero, either way (radians). The turrets are stacked, so keep
     * this inside the range where wires/the other turret aren't in the way. Shots needing more are skipped.
     */
    public static double TURRET_MAX_ANGLE_RAD = Math.PI;

    /** Flywheel diameter in inches. */
    public static double FLYWHEEL_DIAMETER_IN = 4.0;
    /** Encoder ticks per flywheel revolution (28 for a bare goBILDA/REV motor at 1:1). */
    public static double FLYWHEEL_TICKS_PER_REV = 28.0;
    /** Ball exit speed / wheel surface speed. Usually ~0.4-0.6; measure it. */
    public static double LAUNCH_EFFICIENCY = 0.5;
    /** Lead shots for the robot's velocity (shoot while moving). Turn off to aim as if standing still. */
    public static boolean LEAD_MOVING_SHOTS = true;
    /** Flywheel counts as "at speed" within this many ticks/s of its target. */
    public static double FLYWHEEL_TOLERANCE_TICKS_PER_SEC = 50;
    // =========================================================================

    public Shooter(HardwareMap hardwareMap) {
        this(hardwareMap, null);
    }

    public Shooter(HardwareMap hardwareMap, Follower follower) {
        this.follower = follower;
        nectar = new LauncherUnit(ShotCalculator.Ball.NECTAR,
                initFlywheel(hardwareMap, "nectarMotor"),
                initTurret(hardwareMap, "nectarTurret"),
                initServo(hardwareMap, "nectarHood"));
        pollen = new LauncherUnit(ShotCalculator.Ball.POLLEN,
                initFlywheel(hardwareMap, "pollenMotor"),
                initTurret(hardwareMap, "pollenTurret"),
                initServo(hardwareMap, "pollenHood"));
    }

    private static MotorEx initFlywheel(HardwareMap hardwareMap, String name) {
        MotorEx flywheel = new MotorEx(hardwareMap, name);
        // setVelocity() uses the hub's built-in velocity PID, which needs RUN_USING_ENCODER
        flywheel.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        return flywheel;
    }

    /** Turret must start at its zero (nectar pointing forward, pollen pointing backward). */
    private static MotorEx initTurret(HardwareMap hardwareMap, String name) {
        try {
            MotorEx turret = new MotorEx(hardwareMap, name);
            turret.resetEncoder();
            turret.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
            turret.setRunMode(Motor.RunMode.PositionControl);
            turret.setPositionCoefficient(TURRET_KP);
            turret.setPositionTolerance(TURRET_TOLERANCE_TICKS);
            return turret;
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

    private LauncherUnit unit(ShotCalculator.Ball ball) {
        return ball == ShotCalculator.Ball.NECTAR ? nectar : pollen;
    }

    @Override
    public void periodic() {
        // Tracking: recalculate both shots from the current pose every loop, so the turrets, hoods and
        // flywheels follow the target while the robot drives.
        if (tracking) {
            shoot();
        }

        // MotorEx position control only recalculates when set() is called, so drive both every loop.
        driveTurret(nectar);
        driveTurret(pollen);
    }

    private static void driveTurret(LauncherUnit unit) {
        if (unit.turret == null || !unit.turretActive) return;
        if (unit.turret.atTargetPosition()) {
            unit.turret.stopMotor();
        } else {
            unit.turret.set(TURRET_MAX_POWER);
        }
    }

    // ----- target -----

    /** Field position of the goal to aim at (the default is the blue-side goal). */
    public void setTarget(double x, double y) {
        targetX = x;
        targetY = y;
    }

    /** Goal position plus the field direction its opening faces (radians; Double.NaN = ignore). */
    public void setTarget(double x, double y, double openingFacingRad) {
        setTarget(x, y);
        targetFacingRad = openingFacingRad;
    }

    /** Change only which way the opening faces, e.g. when the HIVE tips. */
    public void setTargetFacing(double openingFacingRad) {
        targetFacingRad = openingFacingRad;
    }

    // ----- tracking -----

    /** Keep aiming and spinning up both launchers every loop until stopTracking() or stop(). */
    public void startTracking() {
        tracking = true;
    }

    /** Stop re-aiming every loop (motors keep their last command; call stop() to stop them). */
    public void stopTracking() {
        tracking = false;
    }

    public boolean isTracking() {
        return tracking;
    }

    // ----- status, per launcher -----

    /** Whether the last calculated shot for this ball's launcher can be made (and the turret can reach it). */
    public boolean lastShotPossible(ShotCalculator.Ball ball) {
        return unit(ball).lastShotPossible;
    }

    /** The last calculated shot for this ball's launcher (null before the first shot), for telemetry. */
    public ShotCalculator.Shot lastShot(ShotCalculator.Ball ball) {
        return unit(ball).lastShot;
    }

    /** True when this ball's turret is on target (or there is no turret). */
    public boolean turretAtTarget(ShotCalculator.Ball ball) {
        MotorEx turret = unit(ball).turret;
        return turret == null || turret.atTargetPosition();
    }

    /** True when this ball's flywheel is within tolerance of its target speed. */
    public boolean flywheelAtSpeed(ShotCalculator.Ball ball) {
        LauncherUnit u = unit(ball);
        return u.targetTicksPerSec > 0
                && Math.abs(u.flywheel.getVelocity() - u.targetTicksPerSec) <= FLYWHEEL_TOLERANCE_TICKS_PER_SEC;
    }

    /** This launcher's shot is possible, its turret is on target and its flywheel is at speed. */
    public boolean readyToFire(ShotCalculator.Ball ball) {
        return lastShotPossible(ball) && turretAtTarget(ball) && flywheelAtSpeed(ball);
    }

    // ----- shooting -----

    /** Calculates both shots and aims + spins up BOTH launchers (the sorter decides which ball goes where). */
    public void shoot() {
        aimAndSpinUp(nectar);
        aimAndSpinUp(pollen);
    }

    /** Aim + spin up only the front (nectar) launcher. */
    public void nectarRotation() {
        aimAndSpinUp(nectar);
    }

    /** Aim + spin up only the back (pollen) launcher. */
    public void pollenRotation() {
        aimAndSpinUp(pollen);
    }

    private void aimAndSpinUp(LauncherUnit unit) {
        if (follower == null || follower.pose() == null) {
            unit.lastShotPossible = false;
            return;
        }
        // Field-frame velocity from the localizer (Pinpoint), used to lead shots while moving
        Velocity vel = LEAD_MOVING_SHOTS ? follower.velocity() : null;
        double vx = vel != null ? vel.vx : 0;
        double vy = vel != null ? vel.vy : 0;
        double omega = vel != null ? vel.omega : 0;

        ShotCalculator.Shot shot = ShotCalculator.calculate(
                follower.pose().x(), follower.pose().y(), follower.pose().heading(),
                vx, vy, omega,
                targetX, targetY, targetFacingRad, unit.ball
        );
        applyShot(unit, shot);
    }

    private void applyShot(LauncherUnit unit, ShotCalculator.Shot shot) {
        unit.lastShot = shot;
        unit.lastShotPossible = shot != null && shot.possible
                && Math.abs(shot.turretRad) <= TURRET_MAX_ANGLE_RAD;
        if (!unit.lastShotPossible) {
            // Can't make this shot from here: leave the turret/hood where they are and stop the flywheel
            unit.targetTicksPerSec = 0;
            unit.flywheel.setVelocity(0);
            return;
        }

        boolean isPollen = unit.ball == ShotCalculator.Ball.POLLEN;
        double ticksPerRadian = isPollen ? POLLEN_TURRET_TICKS_PER_RADIAN : NECTAR_TURRET_TICKS_PER_RADIAN;

        // 1. Adjust this launcher's hood
        if (unit.hood != null) {
            unit.hood.setPosition(ShotCalculator.hoodDegToServo(ShotCalculator.launcherFor(unit.ball), shot.hoodDeg));
        }

        // 2. Set this launcher's turret target; periodic() drives it there
        if (unit.turret != null) {
            unit.turret.setTargetPosition((int) Math.round(shot.turretRad * ticksPerRadian));
            unit.turretActive = true;
        }

        // 3. Spin up this launcher's flywheel (ShotCalculator gives in/s, motors want ticks/s)
        unit.targetTicksPerSec = exitSpeedToTicksPerSec(shot.exitSpeed);
        unit.flywheel.setVelocity(unit.targetTicksPerSec);
    }

    /** Ball exit speed (in/s) -> flywheel encoder velocity (ticks/s). */
    public static double exitSpeedToTicksPerSec(double exitSpeedInPerSec) {
        double wheelSurfaceSpeed = exitSpeedInPerSec / LAUNCH_EFFICIENCY;
        double revsPerSec = wheelSurfaceSpeed / (Math.PI * FLYWHEEL_DIAMETER_IN);
        return revsPerSec * FLYWHEEL_TICKS_PER_REV;
    }

    /** Stops tracking, both flywheels and both turrets. */
    public void stop() {
        tracking = false;
        stopUnit(nectar);
        stopUnit(pollen);
    }

    private static void stopUnit(LauncherUnit unit) {
        unit.targetTicksPerSec = 0;
        unit.flywheel.setVelocity(0);
        unit.turretActive = false;
        if (unit.turret != null) unit.turret.stopMotor();
    }
}
