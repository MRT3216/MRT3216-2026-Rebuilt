package frc.robot.util.control;

/**
 * Estimates how fast an aim goal is moving, from successive goal positions, so a turret can lead
 * a moving target instead of lagging it (see {@link ProfiledMechanismController#calculate(double,
 * double, double, double, double)}).
 *
 * <p>The raw difference is low-pass filtered to calm vision noise. A jump larger than {@code
 * maxStep} in one loop (the goal wrapped to the other side of the travel, or a new target was
 * picked) is not motion: the estimate resets to zero. Pure math, unit tested.
 */
public final class GoalVelocityEstimator {
    private final double maxStep;
    private final double maxVelocity;
    private final double smoothing;

    private double lastGoal = Double.NaN;
    private double velocity = 0.0;

    /**
     * @param maxStep largest goal change in one loop still treated as motion (rot)
     * @param maxVelocity estimate is clamped to +/- this (rot/s)
     * @param smoothing filter weight on the newest sample, 0 (frozen) to 1 (no filter)
     */
    public GoalVelocityEstimator(double maxStep, double maxVelocity, double smoothing) {
        if (!(maxStep > 0) || !(maxVelocity > 0) || !(smoothing > 0) || smoothing > 1) {
            throw new IllegalArgumentException("maxStep, maxVelocity > 0 and 0 < smoothing <= 1");
        }
        this.maxStep = maxStep;
        this.maxVelocity = maxVelocity;
        this.smoothing = smoothing;
    }

    /** Forget history; the next sample gives zero velocity. */
    public void reset() {
        lastGoal = Double.NaN;
        velocity = 0.0;
    }

    /**
     * Add this loop's goal and return the filtered goal velocity.
     *
     * @param goal goal position this loop (rot)
     * @param dtSeconds loop period (s)
     * @return estimated goal velocity (rot/s)
     */
    public double update(double goal, double dtSeconds) {
        if (!Double.isFinite(goal) || !Double.isFinite(dtSeconds) || dtSeconds <= 0) {
            reset();
            return 0.0;
        }
        if (Double.isNaN(lastGoal) || Math.abs(goal - lastGoal) > maxStep) {
            lastGoal = goal;
            velocity = 0.0;
            return 0.0;
        }
        double raw = (goal - lastGoal) / dtSeconds;
        lastGoal = goal;
        velocity += smoothing * (raw - velocity);
        velocity = Math.max(-maxVelocity, Math.min(maxVelocity, velocity));
        return velocity;
    }
}
