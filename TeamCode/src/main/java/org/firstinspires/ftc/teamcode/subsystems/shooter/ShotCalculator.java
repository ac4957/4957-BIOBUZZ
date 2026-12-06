package org.firstinspires.ftc.teamcode.subsystems.shooter;

/**
 * Shot calculator for FLYWHEEL launchers with adjustable hoods, one launcher per ball type:
 * NECTAR fires from the FRONT launcher, POLLEN from the BACK launcher. Each launcher is on its own
 * turret (the turrets are stacked on top of each other), so each has its own height, mount position,
 * turret "zero" direction, hood range and flywheel speed range. See {@link Launcher}.
 *
 * Plan for every shot:
 *   1. Aim: work out which way to point (phi) and how far away the target is (d), from THIS launcher.
 *   2. Pick the hood angle (theta) that makes the ball drop steeply into the CELL.
 *   3. Work out the exit speed (v) that angle needs.
 *   4. If that speed is faster (or slower) than the flywheel can launch, use the max (or min)
 *      speed instead, and solve for the hood angle that works with that speed.
 *   5. Reject the shot if the ball would not be falling steeply enough when it reaches the CELL.
 *
 * Shooter converts exitSpeed (in/s) into flywheel ticks/s with Shooter.exitSpeedToTicksPerSec().
 *
 * Units: distances in INCHES, speeds in INCHES/SECOND, angles in RADIANS (unless the name ends in "Deg").
 *
 * Example use inside an OpMode (with Pedro Pathing 3):
 *
 *   Pose p = follower.pose();
 *   ShotCalculator.Shot shot = ShotCalculator.calculate(
 *           p.x(), p.y(), p.heading(), targetX, targetY, ShotCalculator.Ball.POLLEN);
 *
 *   if (shot.possible) {
 *       // move the pollen turret by shot.turretRad (already relative to that turret's zero)
 *       pollenHood.setPosition(ShotCalculator.hoodDegToServo(ShotCalculator.POLLEN_LAUNCHER, shot.hoodDeg));
 *       pollenFlywheel.setVelocity(Shooter.exitSpeedToTicksPerSec(shot.exitSpeed));
 *   }
 *
 * Remember: the target (x, y) changes every time the HIVE tips,
 * because the other CELL becomes the upward one. Keep both points
 * and switch which one you pass in.
 * Physics only: no air drag or spin. Once real shots are tuned, use interpolate() tables instead.
 */
public class ShotCalculator {

    /** Which game piece is loaded. NECTAR uses the front launcher, POLLEN the back launcher. */
    public enum Ball { POLLEN, NECTAR }

    /** Everything about ONE launcher (turret + hood + flywheel) that changes the shot. */
    public static class Launcher {
        /** Turret pivot position relative to robot center: +X forward, +Y left (inches). */
        public double offsetX;
        public double offsetY;
        /** Height where the ball leaves this launcher, above the tiles (inches). */
        public double z;
        /**
         * Field-relative direction this launcher fires when its turret encoder reads 0, measured from the
         * robot's front (radians, counter-clockwise +). 0 = fires forward, Math.PI = fires backward.
         */
        public double turretZeroRad;
        /** Lowest and highest angles this hood can physically reach. */
        public double minHoodDeg;
        public double maxHoodDeg;
        /** Hood servo positions measured at the min and max hood angles. */
        public double servoAtMinHood;
        public double servoAtMaxHood;
        /** Slowest and fastest exit speed (in/s) this flywheel reliably gives its ball. Measure with speedFromTestShot(). */
        public double minExitSpeed;
        public double maxExitSpeed;

        public Launcher(double offsetX, double offsetY, double z, double turretZeroRad,
                        double minHoodDeg, double maxHoodDeg, double servoAtMinHood, double servoAtMaxHood,
                        double minExitSpeed, double maxExitSpeed) {
            this.offsetX = offsetX;
            this.offsetY = offsetY;
            this.z = z;
            this.turretZeroRad = turretZeroRad;
            this.minHoodDeg = minHoodDeg;
            this.maxHoodDeg = maxHoodDeg;
            this.servoAtMinHood = servoAtMinHood;
            this.servoAtMaxHood = servoAtMaxHood;
            this.minExitSpeed = minExitSpeed;
            this.maxExitSpeed = maxExitSpeed;
        }
    }

    // ===================== FILL THESE IN =====================

    /** Gravity in inches per second squared. Don't change. */
    public static final double G = 386.1;

    /** Height of the center of the CELL opening above the tiles. Get from Figure 9-10 / CAD. */
    public static double TARGET_Z = 65.5;   // PLACEHOLDER

    /** How steeply we WANT the ball to come down into the cell (negative = falling). */
    public static double ENTRY_ANGLE_DEG = -50.0;

    /**
     * The flattest arrival we still accept (negative = falling). A ball arriving flatter than this
     * (or still rising) hits the rim instead of dropping in, so the shot is marked impossible.
     */
    public static double MAX_ENTRY_ANGLE_DEG = -20.0;  // PLACEHOLDER: tune by testing

    /**
     * Used instead of the two values above when the launcher is directly BEHIND the hive opening (the
     * opening faces away from it). The ball has to drop over the back rim, so it must come in steeper,
     * which makes the hood angle higher. Between in-front and directly-behind the values blend smoothly.
     */
    public static double ENTRY_ANGLE_BEHIND_DEG = -70.0;       // PLACEHOLDER: tune by testing
    public static double MAX_ENTRY_ANGLE_BEHIND_DEG = -45.0;   // PLACEHOLDER: tune by testing

    /**
     * Shooting while moving: the ball keeps the launcher's velocity, so we aim at a "virtual target" shifted
     * against that velocity by (velocity x flight time). The flight time depends on the aim point, so this
     * is repeated a few times (it settles fast).
     */
    public static int MOVING_SHOT_ITERATIONS = 3;
    /** Launcher speeds below this (in/s) are treated as standing still, to ignore localizer noise. */
    public static double MIN_LEAD_SPEED = 2.0;

    /**
     * FRONT launcher, fires NECTAR. ALL VALUES ARE PLACEHOLDERS: measure on the robot.
     * The turrets are stacked on the same spot, so both use the same offsetX/offsetY; only z differs.
     */
    public static final Launcher NECTAR_LAUNCHER = new Launcher(
            0.0, 0.0,      // offsetX, offsetY: turret pivot relative to robot center
            1.0,           // z: launch height. MEASURE (one launcher is higher than the other)
            0.0,           // turretZeroRad: fires FORWARD when the turret encoder reads 0
            40.0, 70.0,    // hood min/max degrees
            0.0, 1.0,      // hood servo position at min/max hood
            100.0, 450.0   // min/max exit speed (in/s); heavier ball -> slower
    );

    /** BACK launcher, fires POLLEN. ALL VALUES ARE PLACEHOLDERS: measure on the robot. */
    public static final Launcher POLLEN_LAUNCHER = new Launcher(
            0.0, 0.0,      // offsetX, offsetY: same pivot as the nectar turret (stacked)
            1.0,           // z: launch height. MEASURE (one launcher is higher than the other)
            Math.PI,       // turretZeroRad: fires BACKWARD when the turret encoder reads 0
            40.0, 70.0,    // hood min/max degrees
            0.0, 1.0,      // hood servo position at min/max hood
            100.0, 500.0   // min/max exit speed (in/s)
    );

    // =========================================================

    /** The launcher that fires this ball. */
    public static Launcher launcherFor(Ball ball) {
        return ball == Ball.NECTAR ? NECTAR_LAUNCHER : POLLEN_LAUNCHER;
    }

    /** Everything the robot needs to take one shot. */
    public static class Shot {
        public final boolean possible;       // false if this shot can't be made from here
        public final double headingRad;      // field direction to point the launcher (phi)
        public final double turretRad;       // turret angle relative to THIS launcher's zero (what its encoder should read)
        public final double distance;        // d: flat distance from the launcher to the target
        public final double hoodDeg;         // theta: launch angle
        public final double exitSpeed;       // v: ball exit speed in inches/second
        public final double entryDeg;        // angle the ball arrives at the cell (negative = falling)
        public final double behind;          // 0 = in front of (or beside) the opening, 1 = directly behind it
        public final double flightTime;      // seconds from launch to the cell (NaN if impossible)
        public final double aimX;            // the (virtual) point actually aimed at; equals the target when still
        public final double aimY;

        Shot(boolean possible, double headingRad, double turretRad, double distance,
             double hoodDeg, double exitSpeed, double entryDeg, double behind,
             double flightTime, double aimX, double aimY) {
            this.possible = possible;
            this.headingRad = headingRad;
            this.turretRad = turretRad;
            this.distance = distance;
            this.hoodDeg = hoodDeg;
            this.exitSpeed = exitSpeed;
            this.entryDeg = entryDeg;
            this.behind = behind;
            this.flightTime = flightTime;
            this.aimX = aimX;
            this.aimY = aimY;
        }
    }

    /** Shot for the launcher that fires this ball (NECTAR = front, POLLEN = back), ignoring which way the opening faces. */
    public static Shot calculate(double robotX, double robotY, double robotHeading,
                                 double targetX, double targetY, Ball ball) {
        return calculate(launcherFor(ball), robotX, robotY, robotHeading, targetX, targetY, Double.NaN);
    }

    /** Shot for the launcher that fires this ball, with a steeper arc when the launcher is behind the opening. */
    public static Shot calculate(double robotX, double robotY, double robotHeading,
                                 double targetX, double targetY, double openingFacingRad, Ball ball) {
        return calculate(launcherFor(ball), robotX, robotY, robotHeading, targetX, targetY, openingFacingRad);
    }

    /** Shot for the launcher that fires this ball, leading the target for the robot's field velocity. */
    public static Shot calculate(double robotX, double robotY, double robotHeading,
                                 double robotVx, double robotVy, double robotOmega,
                                 double targetX, double targetY, double openingFacingRad, Ball ball) {
        return calculate(launcherFor(ball), robotX, robotY, robotHeading, robotVx, robotVy, robotOmega,
                targetX, targetY, openingFacingRad);
    }

    /** One launcher, robot standing still. */
    public static Shot calculate(Launcher launcher, double robotX, double robotY, double robotHeading,
                                 double targetX, double targetY, double openingFacingRad) {
        return calculate(launcher, robotX, robotY, robotHeading, 0, 0, 0, targetX, targetY, openingFacingRad);
    }

    /**
     * The main calculation, for one specific launcher, with the robot possibly moving.
     *
     * @param launcher     which launcher is shooting (its position, height and limits)
     * @param robotX       robot X on the field (from your localizer)
     * @param robotY       robot Y on the field
     * @param robotHeading robot heading in radians
     * @param robotVx      robot FIELD-frame X velocity (in/s), e.g. follower.velocity().vx
     * @param robotVy      robot FIELD-frame Y velocity (in/s), e.g. follower.velocity().vy
     * @param robotOmega   robot turn rate (rad/s, counter-clockwise +), e.g. follower.velocity().omega
     * @param targetX      X of the upward CELL opening center
     * @param targetY      Y of the upward CELL opening center
     * @param openingFacingRad field direction the opening faces (radians, 0 = +X, counter-clockwise +).
     *                     A launcher on that side is "in front"; on the far side it's "behind".
     *                     Pass Double.NaN to ignore it (always treated as in front).
     */
    public static Shot calculate(Launcher launcher, double robotX, double robotY, double robotHeading,
                                 double robotVx, double robotVy, double robotOmega,
                                 double targetX, double targetY, double openingFacingRad) {

        // --- Step 1: where is this launcher on the field, and how fast is it moving? ---
        double cosH = Math.cos(robotHeading);
        double sinH = Math.sin(robotHeading);
        double rx = launcher.offsetX * cosH - launcher.offsetY * sinH;   // launcher offset, field frame
        double ry = launcher.offsetX * sinH + launcher.offsetY * cosH;
        double shooterX = robotX + rx;
        double shooterY = robotY + ry;
        // Launcher velocity = robot velocity + the extra speed from the robot spinning (omega x r)
        double launcherVx = robotVx - robotOmega * ry;
        double launcherVy = robotVy + robotOmega * rx;
        boolean moving = Math.hypot(launcherVx, launcherVy) >= MIN_LEAD_SPEED;

        // --- Step 2: how far behind the opening is the launcher? ---
        // The ball's path over the ground still ends at the REAL target, so use that here.
        // (target -> launcher) is the direction the ball comes FROM. Compare it with the way the opening
        // faces: same way = in front (0), sideways = 0, opposite = directly behind (1).
        double realDx = targetX - shooterX;
        double realDy = targetY - shooterY;
        double realD = Math.hypot(realDx, realDy);
        double behind = 0;
        if (!Double.isNaN(openingFacingRad) && realD > 1e-6) {
            double fromAngle = Math.atan2(-realDy, -realDx);
            behind = Math.max(0, -Math.cos(fromAngle - openingFacingRad));
        }

        // --- Step 3: solve, then shift the aim point against the launcher's velocity and re-solve ---
        Shot shot = solve(launcher, shooterX, shooterY, robotHeading, targetX, targetY, realD, behind);
        if (moving) {
            for (int i = 0; i < MOVING_SHOT_ITERATIONS; i++) {
                if (!(shot.flightTime > 0)) break;   // no valid flight time to lead with
                double aimX = targetX - launcherVx * shot.flightTime;
                double aimY = targetY - launcherVy * shot.flightTime;
                shot = solve(launcher, shooterX, shooterY, robotHeading, aimX, aimY, realD, behind);
            }
        }
        return shot;
    }

    /**
     * Solves one shot from the launcher at (shooterX, shooterY) aimed at (aimX, aimY), as if standing still.
     * realD is the distance to the REAL target: when leading a moving shot, the ball covers realD over the
     * ground while the calculation uses the aim distance d, so entry angles are scaled by realD / d.
     */
    private static Shot solve(Launcher launcher, double shooterX, double shooterY, double robotHeading,
                              double aimX, double aimY, double realD, double behind) {
        // --- direction (phi), distance (d), height (h) ---
        double dx = aimX - shooterX;
        double dy = aimY - shooterY;
        double d = Math.hypot(dx, dy);
        double heading = Math.atan2(dy, dx);
        // Turret angle measured from where THIS turret points at encoder 0 (forward or backward)
        double turret = wrapAngle(heading - robotHeading - launcher.turretZeroRad);
        double h = TARGET_Z - launcher.z;

        double minHood = Math.toRadians(launcher.minHoodDeg);
        double maxHood = Math.toRadians(launcher.maxHoodDeg);

        // Ground slope = (slope in this calculation) / scale. Same vertical motion, different horizontal speed.
        double scale = (d > 1e-6 && realD > 1e-6) ? realD / d : 1.0;
        double wantedEntryDeg = lerp(ENTRY_ANGLE_DEG, ENTRY_ANGLE_BEHIND_DEG, behind);
        double maxEntryDeg = lerp(MAX_ENTRY_ANGLE_DEG, MAX_ENTRY_ANGLE_BEHIND_DEG, behind);

        // --- the ideal hood angle (steep entry), kept inside the hood's limits ---
        // tan(theta) = 2h/d - tan(alpha). Steeper alpha (behind the opening) -> higher theta.
        double tanAlpha = Math.tan(Math.toRadians(wantedEntryDeg)) * scale;
        double theta = clamp(Math.atan(2 * h / d - tanAlpha), minHood, maxHood);

        // --- the exit speed that angle needs ---
        double v = speedForAngle(d, h, theta);
        if (Double.isNaN(v)) {
            // Even the steepest hood angle can't get up to the cell from here (too close).
            return new Shot(false, heading, turret, realD, Math.toDegrees(theta), 0, Double.NaN, behind,
                    Double.NaN, aimX, aimY);
        }

        // --- if the flywheel can't give that speed, use its limit and re-solve the angle ---
        if (v > launcher.maxExitSpeed || v < launcher.minExitSpeed) {
            v = clamp(v, launcher.minExitSpeed, launcher.maxExitSpeed);
            theta = angleForSpeed(d, h, v, minHood, maxHood);
            if (Double.isNaN(theta)) {
                // No hood angle works at this speed: too far, or too close.
                return new Shot(false, heading, turret, realD, 0, v, Double.NaN, behind,
                        Double.NaN, aimX, aimY);
            }
        }

        // --- the ball must be falling steeply enough when it reaches the cell ---
        // Slope at the aim point is 2h/d - tan(theta); positive means the ball is still rising.
        double entryDeg = Math.toDegrees(Math.atan((2 * h / d - Math.tan(theta)) / scale));
        boolean possible = entryDeg <= maxEntryDeg;
        double flightTime = d / (v * Math.cos(theta));

        return new Shot(possible, heading, turret, realD, Math.toDegrees(theta), v, entryDeg, behind,
                flightTime, aimX, aimY);
    }

    /**
     * Launch speed needed at a given angle:
     * v = sqrt( g d^2 / (2 cos^2(theta) (d tan(theta) - h)) )
     * Returns NaN if this angle can never reach the target.
     */
    public static double speedForAngle(double d, double h, double theta) {
        double cosT = Math.cos(theta);
        double gap = d * Math.tan(theta) - h;
        if (gap <= 0) return Double.NaN;
        return Math.sqrt(G * d * d / (2 * cosT * cosT * gap));
    }

    /**
     * Hood angle needed at a FIXED launch speed, using the quadratic formula:
     *   a*T^2 - d*T + (h + a) = 0,  where T = tan(theta) and a = g d^2 / (2 v^2)
     *
     * There are usually two answers: a high lob and a flatter shot.
     * This returns the HIGH one if the hood can reach it (steeper drop into the cell),
     * otherwise the low one, otherwise NaN.
     */
    public static double angleForSpeed(double d, double h, double v,
                                       double minHood, double maxHood) {
        double a = G * d * d / (2 * v * v);
        double underRoot = d * d - 4 * a * (h + a);
        if (underRoot < 0) return Double.NaN;        // too far: this speed can't reach

        double root = Math.sqrt(underRoot);
        double high = Math.atan((d + root) / (2 * a));
        double low = Math.atan((d - root) / (2 * a));

        double margin = 1e-9;                        // allow tiny rounding errors
        if (high >= minHood - margin && high <= maxHood + margin) return high;
        if (low >= minHood - margin && low <= maxHood + margin) return low;
        return Double.NaN;                           // neither angle fits the hood
    }

    /**
     * Measure the real exit speed with no physics equipment: set the hood to a known angle and the
     * flywheel to a known speed, fire onto the floor, and measure how far away (flat distance) it lands.
     *
     * @param landingDistance flat distance from the launcher to where the ball first hits the floor (in)
     * @param launchHeight    height of the launch point above the floor (in), i.e. that launcher's z
     * @param hoodDeg         hood angle used for the test shot
     * @return exit speed in in/s (NaN if the numbers are impossible)
     */
    public static double speedFromTestShot(double landingDistance, double launchHeight, double hoodDeg) {
        // Same formula as speedForAngle, with the target BELOW the launcher by launchHeight.
        return speedForAngle(landingDistance, -launchHeight, Math.toRadians(hoodDeg));
    }

    /** Hood angle in degrees -> that launcher's hood servo position, assuming the servo moves the hood evenly. */
    public static double hoodDegToServo(Launcher launcher, double hoodDeg) {
        double clamped = clamp(hoodDeg, launcher.minHoodDeg, launcher.maxHoodDeg);
        double fraction = (clamped - launcher.minHoodDeg) / (launcher.maxHoodDeg - launcher.minHoodDeg);
        return launcher.servoAtMinHood + fraction * (launcher.servoAtMaxHood - launcher.servoAtMinHood);
    }

    /**
     * For later: once we've tuned real values on the field, use this instead of the physics.
     * distances must be sorted smallest to largest; values[i] is what worked at distances[i].
     * Make one table per launcher for hood angle and one for exit speed (or flywheel ticks/s).
     */
    public static double interpolate(double[] distances, double[] values, double d) {
        if (d <= distances[0]) return values[0];
        int last = distances.length - 1;
        if (d >= distances[last]) return values[last];
        for (int i = 0; i < last; i++) {
            if (d <= distances[i + 1]) {
                double fraction = (d - distances[i]) / (distances[i + 1] - distances[i]);
                return values[i] + fraction * (values[i + 1] - values[i]);
            }
        }
        return values[last];
    }

    // ----- small helpers -----

    private static double lerp(double a, double b, double t) {
        return a + (b - a) * t;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    /** Keeps an angle between -pi and pi so the turret takes the short way around. */
    private static double wrapAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}
