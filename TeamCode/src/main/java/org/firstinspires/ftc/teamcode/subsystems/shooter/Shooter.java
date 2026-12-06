package org.firstinspires.ftc.teamcode.subsystems.shooter;

import android.graphics.Color;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

/**
 * Two launchers on stacked turrets: NECTAR fires from the front launcher, POLLEN from the back one.
 * Each launcher has its own flywheel, turret motor and hood servo. Hardware config names:
 *   flywheels: "nectarMotor", "pollenMotor"           (required)
 *   turrets:   "nectarTurret", "pollenTurret"         (optional)
 *   hoods:     "nectarHood", "pollenHood"             (optional)
 *   sensor:    "colorSensor"                          (optional)
 * Launcher geometry (height, turret zero, hood range, speed limits) lives in ShotCalculator.
 */
public class Shooter extends SubsystemBase {
    private final MotorEx nectarMotor;
    private final MotorEx pollenMotor;
    private final MotorEx nectarTurret;
    private final MotorEx pollenTurret;
    private final Servo nectarHood;
    private final Servo pollenHood;
    private final Follower follower;
    private NormalizedColorSensor colorSensor;

    private boolean isPollen = true;
    private double targetX = 0;      // TODO: real goal location (LoopTimeTest uses 72, 72)
    private double targetY = 66.5;
    /**
     * Field direction the hive opening faces (radians, 0 = +X, counter-clockwise +). Shots from behind it
     * use a steeper arc. PLACEHOLDER: set to the real direction (and update it when the HIVE tips).
     * Double.NaN turns the behind-the-opening adjustment off.
     */
    private double targetFacingRad = 0;

    private boolean nectarTurretActive = false;
    private boolean pollenTurretActive = false;
    private boolean lastShotPossible = false;
    private ShotCalculator.Shot lastShot = null;

    /** When true, periodic() re-aims the turret/hood and re-sets the flywheel speed every loop. */
    private boolean tracking = false;
    private double targetTicksPerSec = 0;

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
        nectarMotor = new MotorEx(hardwareMap, "nectarMotor");
        pollenMotor = new MotorEx(hardwareMap, "pollenMotor");
        // setVelocity() uses the hub's built-in velocity PID, which needs RUN_USING_ENCODER
        nectarMotor.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenMotor.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        nectarTurret = initTurret(hardwareMap, "nectarTurret");
        pollenTurret = initTurret(hardwareMap, "pollenTurret");
        nectarHood = initServo(hardwareMap, "nectarHood");
        pollenHood = initServo(hardwareMap, "pollenHood");

        try {
            colorSensor = hardwareMap.get(NormalizedColorSensor.class, "colorSensor");
        } catch (Exception e) {
            colorSensor = null;
        }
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

    @Override
    public void periodic() {
        updateIsPollen();

        // Tracking: recalculate the shot from the current pose every loop, so the turret, hood and
        // flywheel follow the target while the robot drives.
        if (tracking) {
            shoot();
        }

        // MotorEx position control only recalculates when set() is called, so drive both every loop.
        driveTurret(nectarTurret, nectarTurretActive);
        driveTurret(pollenTurret, pollenTurretActive);
    }

    private static void driveTurret(MotorEx turret, boolean active) {
        if (turret == null || !active) return;
        if (turret.atTargetPosition()) {
            turret.stopMotor();
        } else {
            turret.set(TURRET_MAX_POWER);
        }
    }

    /**
     * Reads the color sensor to determine if the loaded ball is Pollen or Nectar.
     * Updates `isPollen` accordingly.
     */
    public boolean updateIsPollen() {
        if (colorSensor != null) {
            NormalizedRGBA colors = colorSensor.getNormalizedColors();
            float[] hsv = new float[3];
            Color.colorToHSV(colors.toColor(), hsv);
            // Example: Yellow/Gold (Pollen) typically has Hue between 30 and 70 degrees
            isPollen = (hsv[0] >= 30 && hsv[0] <= 70);
        }
        return isPollen;
    }

    public boolean isPollen() {
        return isPollen;
    }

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

    public void setIsPollen(boolean isPollen) {
        this.isPollen = isPollen;
    }

    public boolean lastShotPossible() {
        return lastShotPossible;
    }

    /** The last calculated shot (null before the first shot), for telemetry. */
    public ShotCalculator.Shot lastShot() {
        return lastShot;
    }

    /** True when the turret for the currently loaded ball is on target (or there is no turret). */
    public boolean turretAtTarget() {
        MotorEx turret = isPollen ? pollenTurret : nectarTurret;
        return turret == null || turret.atTargetPosition();
    }

    /** Keep aiming and spinning up for the loaded ball every loop until stopTracking() or stop(). */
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

    /** True when the loaded ball's flywheel is within tolerance of its target speed. */
    public boolean flywheelAtSpeed() {
        MotorEx flywheel = isPollen ? pollenMotor : nectarMotor;
        return targetTicksPerSec > 0
                && Math.abs(flywheel.getVelocity() - targetTicksPerSec) <= FLYWHEEL_TOLERANCE_TICKS_PER_SEC;
    }

    /** Shot is possible, turret is on target and the flywheel is at speed: safe to feed a ball. */
    public boolean readyToFire() {
        return lastShotPossible && turretAtTarget() && flywheelAtSpeed();
    }

    /**
     * Automatically detects ball type (via color sensor or manual flag), calculates the shot for that
     * ball's launcher, and spins up its flywheel while aiming its turret and hood.
     */
    public void shoot() {
        updateIsPollen();
        if (isPollen) {
            pollenRotation();
        } else {
            nectarRotation();
        }
    }

    public void nectarRotation() {
        aimAndSpinUp(ShotCalculator.Ball.NECTAR);
    }

    public void pollenRotation() {
        aimAndSpinUp(ShotCalculator.Ball.POLLEN);
    }

    private void aimAndSpinUp(ShotCalculator.Ball ball) {
        if (follower == null || follower.pose() == null) {
            lastShotPossible = false;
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
                targetX, targetY, targetFacingRad, ball
        );
        applyShot(shot, ball);
    }

    private void applyShot(ShotCalculator.Shot shot, ShotCalculator.Ball ball) {
        lastShot = shot;
        lastShotPossible = shot != null && shot.possible
                && Math.abs(shot.turretRad) <= TURRET_MAX_ANGLE_RAD;
        if (!lastShotPossible) {
            targetTicksPerSec = 0;
            return;
        }

        boolean pollen = ball == ShotCalculator.Ball.POLLEN;
        ShotCalculator.Launcher launcher = ShotCalculator.launcherFor(ball);
        Servo hood = pollen ? pollenHood : nectarHood;
        MotorEx turret = pollen ? pollenTurret : nectarTurret;
        double ticksPerRadian = pollen ? POLLEN_TURRET_TICKS_PER_RADIAN : NECTAR_TURRET_TICKS_PER_RADIAN;

        // 1. Adjust this launcher's hood
        if (hood != null) {
            hood.setPosition(ShotCalculator.hoodDegToServo(launcher, shot.hoodDeg));
        }

        // 2. Set this launcher's turret target; periodic() drives it there
        if (turret != null) {
            turret.setTargetPosition((int) Math.round(shot.turretRad * ticksPerRadian));
            if (pollen) pollenTurretActive = true; else nectarTurretActive = true;
        }

        // 3. Spin up this launcher's flywheel (ShotCalculator gives in/s, motors want ticks/s)
        double ticksPerSec = exitSpeedToTicksPerSec(shot.exitSpeed);
        targetTicksPerSec = ticksPerSec;
        if (pollen) {
            nectarMotor.setVelocity(0);
            pollenMotor.setVelocity(ticksPerSec);
        } else {
            pollenMotor.setVelocity(0);
            nectarMotor.setVelocity(ticksPerSec);
        }
    }

    /** Ball exit speed (in/s) -> flywheel encoder velocity (ticks/s). */
    public static double exitSpeedToTicksPerSec(double exitSpeedInPerSec) {
        double wheelSurfaceSpeed = exitSpeedInPerSec / LAUNCH_EFFICIENCY;
        double revsPerSec = wheelSurfaceSpeed / (Math.PI * FLYWHEEL_DIAMETER_IN);
        return revsPerSec * FLYWHEEL_TICKS_PER_REV;
    }

    public void stop() {
        tracking = false;
        targetTicksPerSec = 0;
        nectarMotor.setVelocity(0);
        pollenMotor.setVelocity(0);
        nectarTurretActive = false;
        pollenTurretActive = false;
        if (nectarTurret != null) nectarTurret.stopMotor();
        if (pollenTurret != null) pollenTurret.stopMotor();
    }
}
