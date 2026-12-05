package org.firstinspires.ftc.teamcode.subsystems.shooter;

import android.graphics.Color;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

public class Shooter extends SubsystemBase {
    private final MotorEx nectarMotor;
    private final MotorEx pollenMotor;
    private MotorEx turretMotor;
    private Servo hoodServo;
    private final Follower follower;
    private NormalizedColorSensor colorSensor;

    private boolean isPollen = true;
    private double targetX = 0;      // TODO: real goal location (LoopTimeTest uses 72, 72)
    private double targetY = 66.5;

    private boolean turretActive = false;
    private boolean lastShotPossible = false;

    // ===================== TUNE THESE (all PLACEHOLDERS) =====================
    /** Turret encoder ticks per radian of turret rotation (motor ticks/rev * gear ratio / 2pi). */
    public static double TURRET_TICKS_PER_RADIAN = 1000.0;
    /** Turret P gain: power per tick of error. Start small; raise until it's snappy without oscillating. */
    public static double TURRET_KP = 0.005;
    /** Turret is "at target" within this many ticks. */
    public static double TURRET_TOLERANCE_TICKS = 10;
    /** Max power the turret may use. */
    public static double TURRET_MAX_POWER = 0.6;

    /** Flywheel diameter in inches. */
    public static double FLYWHEEL_DIAMETER_IN = 4.0;
    /** Encoder ticks per flywheel revolution (28 for a bare goBILDA/REV motor at 1:1). */
    public static double FLYWHEEL_TICKS_PER_REV = 28.0;
    /** Ball exit speed / wheel surface speed. Usually ~0.4-0.6; measure it. */
    public static double LAUNCH_EFFICIENCY = 0.5;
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

        try {
            turretMotor = new MotorEx(hardwareMap, "turretMotor");
            turretMotor.resetEncoder(); // turret must start pointing straight forward
            turretMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
            turretMotor.setRunMode(Motor.RunMode.PositionControl);
            turretMotor.setPositionCoefficient(TURRET_KP);
            turretMotor.setPositionTolerance(TURRET_TOLERANCE_TICKS);
        } catch (Exception e) {
            turretMotor = null;
        }

        try {
            hoodServo = hardwareMap.get(Servo.class, "hoodServo");
        } catch (Exception e) {
            hoodServo = null;
        }

        try {
            colorSensor = hardwareMap.get(NormalizedColorSensor.class, "colorSensor");
        } catch (Exception e) {
            colorSensor = null;
        }
    }

    @Override
    public void periodic() {
        updateIsPollen();

        // MotorEx position control only recalculates when set() is called, so drive it every loop.
        if (turretMotor != null && turretActive) {
            if (turretMotor.atTargetPosition()) {
                turretMotor.stopMotor();
            } else {
                turretMotor.set(TURRET_MAX_POWER);
            }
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

    public void setIsPollen(boolean isPollen) {
        this.isPollen = isPollen;
    }

    public boolean lastShotPossible() {
        return lastShotPossible;
    }

    public boolean turretAtTarget() {
        return turretMotor == null || turretMotor.atTargetPosition();
    }

    /**
     * Automatically detects ball type (via color sensor or manual flag),
     * calculates shot via ShotCalculator, and spins up the matching motor while aiming turret and hood.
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
        ShotCalculator.Shot shot = ShotCalculator.calculate(
                follower.pose().x(), follower.pose().y(), follower.pose().heading(), targetX, targetY, ball
        );
        applyShot(shot, ball == ShotCalculator.Ball.POLLEN);
    }

    private void applyShot(ShotCalculator.Shot shot, boolean isPollenShot) {
        lastShotPossible = shot != null && shot.possible;
        if (!lastShotPossible) return;

        // 1. Adjust Hood Servo angle
        if (hoodServo != null) {
            hoodServo.setPosition(ShotCalculator.hoodDegToServo(shot.hoodDeg));
        }

        // 2. Set the turret target; periodic() drives it there
        if (turretMotor != null) {
            turretMotor.setTargetPosition((int) Math.round(shot.turretRad * TURRET_TICKS_PER_RADIAN));
            turretActive = true;
        }

        // 3. Set launcher motor velocity (ShotCalculator gives in/s, motors want ticks/s)
        double ticksPerSec = exitSpeedToTicksPerSec(shot.exitSpeed);
        if (isPollenShot) {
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
        nectarMotor.setVelocity(0);
        pollenMotor.setVelocity(0);
        turretActive = false;
        if (turretMotor != null) turretMotor.stopMotor();
    }
}
