package frc.robot.util.control;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

/**
 * Motion-profiled position controller for a rotating mechanism (turret, arm), run on the roboRIO.
 *
 * <p>Each loop it steps a trapezoidal profile toward the goal, computes a feedforward from the
 * profile's velocity and acceleration, adds proportional and derivative feedback on the error to
 * the profile reference, and returns one voltage. Everything is in plain units: mechanism
 * <b>rotations</b>, rotations per second, and <b>volts</b>. Nothing here uses the REV on-board
 * units (duty cycle per rotation, per-millisecond kD) that made the 2026 gains hard to reason
 * about.
 *
 * <p>The returned {@link Output} carries the reference and the feedforward and feedback parts so
 * the subsystem can log them. Plotting reference against measured position in AdvantageScope shows
 * lag, overshoot and feedforward error directly, which the SPARK's MAXMotion profile never exposed.
 *
 * <p>Feedforward:
 *
 * <pre>
 * V_ff = kS * sign(v_ref) + [kV, kA part] + kG * cos(2 * pi * (position + gravityZero))
 * </pre>
 *
 * The kV and kA part is the voltage that moves the motor from this loop's reference velocity to the
 * next one, using the exact discrete motor model (about kV * v + kA * a for slow changes).
 *
 * <p>When the profile has finished but the mechanism is still more than {@code staticDeadband} away
 * from the reference, kS is applied in the direction of the error instead. Without that, friction
 * stops a turret a few degrees short (REV applies kS only along the desired velocity, which is zero
 * at rest).
 *
 * <p>Pure math with no hardware or WPILib runtime, so it is covered by unit tests.
 */
public final class ProfiledMechanismController {
    /**
     * Gains, in volts and mechanism rotations.
     *
     * @param kS static friction voltage (V)
     * @param kV velocity gain (V per rot/s)
     * @param kA acceleration gain (V per rot/s^2)
     * @param kG gravity gain at horizontal (V); 0 for a turret
     * @param kP proportional gain on position error (V per rot)
     * @param kD derivative gain on velocity error (V per rot/s)
     */
    public record Gains(double kS, double kV, double kA, double kG, double kP, double kD) {
        public Gains {
            if (!allFinite(kS, kV, kA, kG, kP, kD)) {
                throw new IllegalArgumentException("gains must be finite");
            }
        }
    }

    /**
     * Limits and tolerances, in mechanism rotations and volts.
     *
     * @param maxVelocity profile cruise velocity (rot/s)
     * @param maxAcceleration profile acceleration (rot/s^2)
     * @param maxVolts output clamp (V); start low (about 2 V) for a first bench test
     * @param minPosition lowest goal allowed, and the reverse output cutoff (rot)
     * @param maxPosition highest goal allowed, and the forward output cutoff (rot)
     * @param tolerance distance from the goal that counts as arrived (rot)
     * @param staticDeadband error below which kS is not applied at rest (rot)
     * @param resyncError if the reference gets this far from the measurement (mechanism blocked or
     *     disabled), the profile restarts from the measured state (rot)
     * @param gravityZero rotations to add to the mechanism position so that 0 is horizontal; used
     *     only for kG
     */
    public record Limits(
            double maxVelocity,
            double maxAcceleration,
            double maxVolts,
            double minPosition,
            double maxPosition,
            double tolerance,
            double staticDeadband,
            double resyncError,
            double gravityZero) {
        public Limits {
            if (!allFinite(
                    maxVelocity,
                    maxAcceleration,
                    maxVolts,
                    minPosition,
                    maxPosition,
                    tolerance,
                    staticDeadband,
                    resyncError,
                    gravityZero)) {
                throw new IllegalArgumentException("limits must be finite");
            }
            if (maxVelocity <= 0 || maxAcceleration <= 0) {
                throw new IllegalArgumentException("maxVelocity and maxAcceleration must be > 0");
            }
            if (maxVolts <= 0) {
                throw new IllegalArgumentException("maxVolts must be > 0");
            }
            if (minPosition >= maxPosition) {
                throw new IllegalArgumentException("minPosition must be below maxPosition");
            }
            if (tolerance < 0 || staticDeadband < 0 || resyncError <= 0) {
                throw new IllegalArgumentException("tolerance, staticDeadband >= 0 and resyncError > 0");
            }
        }
    }

    /**
     * One loop's result. All positions in rotations, velocities in rot/s, voltages in volts.
     *
     * @param volts the voltage to apply, already clamped and limit-checked
     * @param goalPosition goal after clamping to the travel limits
     * @param referencePosition profile position this loop
     * @param referenceVelocity profile velocity this loop
     * @param referenceAcceleration profile acceleration this loop
     * @param feedforwardVolts feedforward part before the clamp
     * @param feedbackVolts feedback part before the clamp
     * @param atGoal true when the profile has finished and the mechanism is within tolerance
     */
    public record Output(
            double volts,
            double goalPosition,
            double referencePosition,
            double referenceVelocity,
            double referenceAcceleration,
            double feedforwardVolts,
            double feedbackVolts,
            boolean atGoal) {}

    private static final double kVelocityEpsilon = 1e-6;

    private Gains gains;
    private final Limits limits;
    private TrapezoidProfile profile;
    private double maxVolts;

    private TrapezoidProfile.State reference = new TrapezoidProfile.State();
    private boolean initialized = false;

    public ProfiledMechanismController(Gains gains, Limits limits) {
        this.gains = gains;
        this.limits = limits;
        this.maxVolts = limits.maxVolts();
        this.profile =
                new TrapezoidProfile(
                        new TrapezoidProfile.Constraints(limits.maxVelocity(), limits.maxAcceleration()));
    }

    /**
     * Restart the profile from the given state. Call when the mechanism is enabled or after it was
     * driven open loop, so the profile does not start from a stale reference.
     *
     * @param position measured position (rot)
     * @param velocity measured velocity (rot/s)
     */
    public void reset(double position, double velocity) {
        reference = new TrapezoidProfile.State(position, velocity);
        initialized = true;
    }

    /**
     * Lower the output clamp at runtime, for example to 2 V during a first bench test. Values above
     * the configured {@link Limits#maxVolts()} are capped to it.
     *
     * @param volts the new clamp (V), must be positive
     */
    public void setMaxVolts(double volts) {
        if (!Double.isFinite(volts) || volts <= 0) {
            throw new IllegalArgumentException("volts must be finite and > 0");
        }
        maxVolts = Math.min(volts, limits.maxVolts());
    }

    /**
     * Replace the gains, for live tuning. Takes effect on the next loop; the profile carries on from
     * where it is.
     *
     * @param newGains the gains to use from now on
     */
    public void setGains(Gains newGains) {
        gains = newGains;
    }

    /**
     * Change the profile's speed and acceleration, for live tuning. Values above the configured
     * {@link Limits} are capped to them.
     *
     * @param maxVelocity cruise velocity (rot/s), must be positive
     * @param maxAcceleration acceleration (rot/s^2), must be positive
     */
    public void setProfileLimits(double maxVelocity, double maxAcceleration) {
        if (!allFinite(maxVelocity, maxAcceleration) || maxVelocity <= 0 || maxAcceleration <= 0) {
            throw new IllegalArgumentException("profile limits must be finite and > 0");
        }
        profile =
                new TrapezoidProfile(
                        new TrapezoidProfile.Constraints(
                                Math.min(maxVelocity, limits.maxVelocity()),
                                Math.min(maxAcceleration, limits.maxAcceleration())));
    }

    /** Returns the output clamp currently in force (V). */
    public double getMaxVolts() {
        return maxVolts;
    }

    /**
     * Run one loop toward a fixed goal.
     *
     * @param measuredPosition mechanism position (rot)
     * @param measuredVelocity mechanism velocity (rot/s)
     * @param goalPosition target position (rot); clamped to the travel limits
     * @param dtSeconds loop period (s), normally 0.02
     * @return the voltage to apply and the values to log
     */
    public Output calculate(
            double measuredPosition, double measuredVelocity, double goalPosition, double dtSeconds) {
        return calculate(measuredPosition, measuredVelocity, goalPosition, 0.0, dtSeconds);
    }

    /**
     * Run one loop toward a goal that may be moving, such as a turret tracking a target while the
     * robot turns. Passing the target's velocity lets the profile and kV follow it without lag.
     *
     * @param measuredPosition mechanism position (rot)
     * @param measuredVelocity mechanism velocity (rot/s)
     * @param goalPosition target position (rot); clamped to the travel limits
     * @param goalVelocity target velocity (rot/s); set to 0 when the goal is clamped
     * @param dtSeconds loop period (s), normally 0.02
     * @return the voltage to apply and the values to log
     */
    public Output calculate(
            double measuredPosition,
            double measuredVelocity,
            double goalPosition,
            double goalVelocity,
            double dtSeconds) {
        if (!Double.isFinite(dtSeconds) || dtSeconds <= 0) {
            throw new IllegalArgumentException("dtSeconds must be finite and > 0");
        }

        // A bad sample (NaN or infinite, e.g. a dropped encoder frame) must never reach the motor or
        // the stored profile: output 0 V, forget the reference, and restart from the next good
        // measurement.
        if (!allFinite(measuredPosition, measuredVelocity, goalPosition, goalVelocity)) {
            initialized = false;
            return new Output(0.0, Double.NaN, Double.NaN, 0.0, 0.0, 0.0, 0.0, false);
        }

        double clampedGoal = MathUtil.clamp(goalPosition, limits.minPosition(), limits.maxPosition());
        double clampedGoalVelocity =
                clampedGoal == goalPosition
                        ? MathUtil.clamp(goalVelocity, -limits.maxVelocity(), limits.maxVelocity())
                        : 0.0;

        if (!initialized || Math.abs(reference.position - measuredPosition) > limits.resyncError()) {
            reset(measuredPosition, measuredVelocity);
        }

        TrapezoidProfile.State previous = reference;
        TrapezoidProfile.State next =
                profile.calculate(
                        dtSeconds, previous, new TrapezoidProfile.State(clampedGoal, clampedGoalVelocity));
        double acceleration = (next.velocity - previous.velocity) / dtSeconds;
        reference = next;

        double error = next.position - measuredPosition;
        double staticDirection;
        if (Math.abs(next.velocity) > kVelocityEpsilon) {
            staticDirection = Math.signum(next.velocity);
        } else if (Math.abs(error) > limits.staticDeadband()) {
            staticDirection = Math.signum(error);
        } else {
            staticDirection = 0.0;
        }

        double feedforward =
                gains.kS() * staticDirection
                        + velocityFeedforward(previous.velocity, next.velocity, dtSeconds)
                        + gains.kG() * Math.cos(2.0 * Math.PI * (measuredPosition + limits.gravityZero()));
        // The measurement is from the start of this loop, so compare it with where the profile was then
        // (previous), not where it should be 20 ms from now; that would push early and overshoot.
        double feedback =
                gains.kP() * (previous.position - measuredPosition)
                        + gains.kD() * (previous.velocity - measuredVelocity);

        double volts = MathUtil.clamp(feedforward + feedback, -maxVolts, maxVolts);

        // At or past a travel limit, never push further out. Output back toward the inside is
        // allowed.
        if (measuredPosition >= limits.maxPosition()) {
            volts = Math.min(volts, 0.0);
        } else if (measuredPosition <= limits.minPosition()) {
            volts = Math.max(volts, 0.0);
        }

        boolean profileDone =
                Math.abs(next.position - clampedGoal) < 1e-9
                        && Math.abs(next.velocity - clampedGoalVelocity) < 1e-9;
        boolean atGoal = profileDone && Math.abs(clampedGoal - measuredPosition) <= limits.tolerance();

        return new Output(
                volts,
                clampedGoal,
                next.position,
                next.velocity,
                acceleration,
                feedforward,
                feedback,
                atGoal);
    }

    private static boolean allFinite(double... values) {
        for (double value : values) {
            if (!Double.isFinite(value)) {
                return false;
            }
        }
        return true;
    }

    /**
     * The kV and kA part of the feedforward: the constant voltage that takes the motor from {@code
     * fromVelocity} to {@code toVelocity} in one loop. Uses the exact discrete motor model (the same
     * idea as WPILib's {@code SimpleMotorFeedforward.calculateWithVelocities}). With a turret's time
     * constant (kA / kV, about 15 ms) close to the 20 ms loop, {@code kV * v + kA * a} would lag.
     */
    private double velocityFeedforward(double fromVelocity, double toVelocity, double dtSeconds) {
        double kv = gains.kV();
        double ka = gains.kA();
        if (ka < 1e-9) {
            return kv * toVelocity;
        }
        if (kv < 1e-9) {
            return ka * (toVelocity - fromVelocity) / dtSeconds;
        }
        double decay = Math.exp(-kv * dtSeconds / ka);
        double inputGain = (1.0 - decay) / kv;
        return (toVelocity - decay * fromVelocity) / inputGain;
    }
}
