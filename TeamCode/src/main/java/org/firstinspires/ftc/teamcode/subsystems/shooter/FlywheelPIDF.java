package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.config.Config;

/**
 * Velocity PIDF for a flywheel: power = kV*target + kS + kP*error + kI*integral + kD*derivative.
 * Everything is in encoder ticks/s. Gains are static + @Config, so they can be changed live in
 * FTC Dashboard (192.168.43.1:8080/dash) and are shared by every OpMode that uses the flywheel.
 *
 * TUNING (use the testShooterAndIntake OpMode, graph "target" and "velocity" in Dashboard):
 *   1. kP = kI = kD = 0, kS = 0. Raise kV until the flywheel settles close to the target on its own
 *      (start at 1 / max ticks/s; a bare 6000 rpm motor is ~2800 ticks/s -> kV ~ 0.00036).
 *   2. kS: smallest power that just starts the wheel turning (often 0.02-0.08). Optional.
 *   3. Raise kP until it recovers quickly after a ball goes through, without oscillating.
 *   4. kI only if it sits slightly below target; kD is rarely needed on a flywheel.
 */
@Config
public class FlywheelPIDF {
    public static double kP = 0.0005;
    public static double kI = 0.0;
    public static double kD = 0.0;
    /** Feedforward: power per ticks/s of target. */
    public static double kV = 1.0 / 2800.0;
    /** Static feedforward: power to overcome friction (added whenever the target is above 0). */
    public static double kS = 0.0;
    /** Only integrate when within this many ticks/s of the target (stops wind-up during spin-up). */
    public static double I_ZONE = 200;

    private double integral = 0;
    private double lastError = 0;
    private long lastTimeNanos = -1;
    private double lastPower = 0;

    /**
     * @param targetTicksPerSec desired speed (0 or less = off)
     * @param measuredTicksPerSec current speed from the encoder
     * @return motor power, 0..1 (never reverses, so the wheel coasts down instead of braking)
     */
    public double calculate(double targetTicksPerSec, double measuredTicksPerSec) {
        if (targetTicksPerSec <= 0) {
            reset();
            return 0;
        }

        long now = System.nanoTime();
        double dt = lastTimeNanos < 0 ? 0 : (now - lastTimeNanos) / 1e9;
        lastTimeNanos = now;

        double error = targetTicksPerSec - measuredTicksPerSec;

        if (Math.abs(error) < I_ZONE && dt > 0) {
            integral += error * dt;
        } else {
            integral = 0;
        }
        double derivative = dt > 0 ? (error - lastError) / dt : 0;
        lastError = error;

        double power = kV * targetTicksPerSec + kS
                + kP * error + kI * integral + kD * derivative;
        lastPower = Math.max(0, Math.min(1, power));
        return lastPower;
    }

    /** Clear the integral/derivative history (call when the flywheel is turned off). */
    public void reset() {
        integral = 0;
        lastError = 0;
        lastTimeNanos = -1;
        lastPower = 0;
    }

    /** The last power returned by calculate(), for telemetry. */
    public double lastPower() {
        return lastPower;
    }
}
