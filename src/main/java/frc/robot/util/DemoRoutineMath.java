package frc.robot.util;

/**
 * Pure geometry for the hold-to-run demo routines (seek, orbit, step-back). Everything here works
 * from the robot pose and the demo tag's field point, so the routines need one AprilTag and no
 * field map. No WPILib types, so it is unit-tested directly.
 *
 * <p>All velocities are field-relative, in m/s and rad/s, before the demo speed caps.
 */
public final class DemoRoutineMath {
    private DemoRoutineMath() {}

    /** Field-relative drive request: m/s and rad/s. */
    public record Velocity(double vx, double vy, double omega) {
        public static final Velocity ZERO = new Velocity(0.0, 0.0, 0.0);

        public double linearSpeed() {
            return Math.hypot(vx, vy);
        }
    }

    // ── Heading ─────────────────────────────────────────────────────────

    /** Wrap an angle to (-pi, pi]. A non-finite angle stays NaN, so it never passes for "aligned". */
    public static double wrap(double radians) {
        if (!Double.isFinite(radians)) return Double.NaN;
        double a = Math.IEEEremainder(radians, 2.0 * Math.PI);
        return a <= -Math.PI ? a + 2.0 * Math.PI : a;
    }

    /** Field bearing from the robot to the target, in radians. */
    public static double bearingToTarget(double rx, double ry, double tx, double ty) {
        return Math.atan2(ty - ry, tx - rx);
    }

    /**
     * Heading error to face the target with the robot's front (where the turret's home points).
     * Positive means turn counter-clockwise.
     */
    public static double faceTargetError(
            double headingRad, double rx, double ry, double tx, double ty) {
        return wrap(bearingToTarget(rx, ry, tx, ty) - headingRad);
    }

    /** Proportional turn toward a heading error, clamped to {@code maxOmega}. */
    public static double turnToward(double errorRad, double kP, double maxOmega) {
        if (!Double.isFinite(errorRad)) return 0.0;
        return clamp(kP * errorRad, -maxOmega, maxOmega);
    }

    // ── Seek ────────────────────────────────────────────────────────────

    /**
     * Seek: spin slowly in place until the tag is in view, then stop. The spin direction is fixed
     * so the crowd sees a deliberate search, not a wobble.
     */
    public static double seekOmega(boolean tagInView, double seekRate) {
        return tagInView ? 0.0 : seekRate;
    }

    // ── Orbit ───────────────────────────────────────────────────────────

    /**
     * Velocity that circles the target at {@code radius}: tangential speed in the orbit direction
     * plus a radial correction that pulls the robot back onto the circle.
     *
     * @param direction +1 counter-clockwise around the target, -1 clockwise
     * @param kRadial m/s of radial correction per meter off the circle
     * @param maxRadialSpeed cap on the radial correction, m/s
     */
    public static Velocity orbitVelocity(
            double rx,
            double ry,
            double tx,
            double ty,
            double radius,
            double tangentialSpeed,
            int direction,
            double kRadial,
            double maxRadialSpeed) {
        double dx = rx - tx;
        double dy = ry - ty;
        double dist = Math.hypot(dx, dy);
        if (!(dist > 1e-6) || !Double.isFinite(dist)) return Velocity.ZERO;
        // Unit vector from the target out to the robot, and its counter-clockwise tangent.
        double ux = dx / dist;
        double uy = dy / dist;
        double txu = -uy;
        double tyu = ux;
        double dir = Math.signum(direction);
        double radial = clamp(kRadial * (radius - dist), -maxRadialSpeed, maxRadialSpeed);
        return new Velocity(
                dir * tangentialSpeed * txu + radial * ux, dir * tangentialSpeed * tyu + radial * uy, 0.0);
    }

    /**
     * Sweep state for the orbit: the robot swings back and forth on an arc of {@code +-sweepRad}
     * around the bearing it started at, so it stays in a small space instead of circling the can.
     */
    public static final class OrbitSweep {
        private final double startAngle;
        private final double sweepRad;
        private int direction;

        /**
         * @param startAngle field angle from the target to the robot when the orbit starts
         * @param sweepRad half-width of the arc
         * @param firstDirection +1 or -1
         */
        public OrbitSweep(double startAngle, double sweepRad, int firstDirection) {
            this.startAngle = startAngle;
            this.sweepRad = Math.abs(sweepRad);
            this.direction = firstDirection >= 0 ? 1 : -1;
        }

        /** Angle swept from the start, in (-pi, pi]. */
        public double swept(double angleTargetToRobot) {
            return wrap(angleTargetToRobot - startAngle);
        }

        /**
         * Direction to move this loop: reverses at each end of the arc and only heads back toward
         * the middle, so it never runs away past an end.
         */
        public int update(double angleTargetToRobot) {
            double s = swept(angleTargetToRobot);
            if (s >= sweepRad) {
                direction = -1;
            } else if (s <= -sweepRad) {
                direction = 1;
            }
            return direction;
        }

        public int direction() {
            return direction;
        }
    }

    /** Field angle from the target out to the robot. */
    public static double angleTargetToRobot(double rx, double ry, double tx, double ty) {
        return Math.atan2(ry - ty, rx - tx);
    }

    // ── Step-back ───────────────────────────────────────────────────────

    /**
     * Velocity along the line from the target through the robot that brings the robot to {@code
     * distance} from the target. Positive moves away from the target.
     */
    public static Velocity radialVelocity(
            double rx, double ry, double tx, double ty, double distance, double kP, double maxSpeed) {
        double dx = rx - tx;
        double dy = ry - ty;
        double dist = Math.hypot(dx, dy);
        if (!(dist > 1e-6) || !Double.isFinite(dist)) return Velocity.ZERO;
        double speed = clamp(kP * (distance - dist), -maxSpeed, maxSpeed);
        return new Velocity(speed * dx / dist, speed * dy / dist, 0.0);
    }

    /** True once the robot is within {@code tolerance} of {@code distance} from the target. */
    public static boolean atDistance(
            double rx, double ry, double tx, double ty, double distance, double tolerance) {
        return Math.abs(Math.hypot(rx - tx, ry - ty) - distance) <= tolerance;
    }

    // ── Pirouette ───────────────────────────────────────────────────────

    /**
     * Pirouette: the heading the chassis should hold at time {@code t}, swaying {@code
     * +-amplitudeRad} around facing the target on a sine of {@code periodSec}. The turret keeps the
     * shot on the can, so the robot-relative target angle stays within {@code +-amplitudeRad}; keep
     * that inside the turret travel.
     */
    public static double pirouetteHeading(
            double bearingToTarget, double amplitudeRad, double periodSec, double t) {
        if (!(periodSec > 0.0) || !Double.isFinite(t)) return wrap(bearingToTarget);
        return wrap(bearingToTarget + amplitudeRad * Math.sin(2.0 * Math.PI * t / periodSec));
    }

    // ── Space limits ────────────────────────────────────────────────────

    /** Leash: true while the robot is within {@code leash} meters of where the routine started. */
    public static boolean withinLeash(double rx, double ry, double sx, double sy, double leash) {
        double d = Math.hypot(rx - sx, ry - sy);
        return Double.isFinite(d) && d <= leash;
    }

    /**
     * Velocity after the space and speed limits: linear speed capped at {@code maxLinear}, turn
     * rate at {@code maxOmega}. Non-finite input becomes a stop.
     */
    public static Velocity capped(Velocity v, double maxLinear, double maxOmega) {
        if (v == null
                || !Double.isFinite(v.vx())
                || !Double.isFinite(v.vy())
                || !Double.isFinite(v.omega())) {
            return Velocity.ZERO;
        }
        double lin = maxLinear > 0.0 ? maxLinear : 0.0;
        double speed = v.linearSpeed();
        double scale = speed > lin && speed > 0.0 ? lin / speed : 1.0;
        double w = maxOmega > 0.0 ? maxOmega : 0.0;
        return new Velocity(v.vx() * scale, v.vy() * scale, clamp(v.omega(), -w, w));
    }

    static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
