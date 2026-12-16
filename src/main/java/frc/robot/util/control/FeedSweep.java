package frc.robot.util.control;

/**
 * Goal generator for the intake "feed sweep": while the robot feeds shots, the intake arm rises
 * slowly from deployed to stowed, pushing the remaining balls toward the spindexer, with a small
 * up-and-down wiggle on top to keep them moving.
 *
 * <p>The sweep only advances while {@code feeding} is true, so if shooting pauses the arm pauses
 * too instead of finishing early. Rising from bottom to top takes {@code riseSeconds} of feeding
 * time. There is no ball sensor on Anubis, so that time is a tunable guess at how long a full hopper
 * takes to empty.
 *
 * <p>Output is a moving goal (position and velocity, in mechanism rotations) for {@link
 * ProfiledMechanismController}, which keeps the motion smooth. Pure math, unit tested.
 */
public final class FeedSweep {
    /**
     * A moving goal.
     *
     * @param position goal position (rot)
     * @param velocity goal velocity (rot/s)
     */
    public record Goal(double position, double velocity) {}

    private final double bottom;
    private final double top;
    private final double riseRate;
    private final double wiggleAmplitude;
    private final double wiggleHz;

    private double base;
    private double phase;

    /**
     * @param bottom lowest goal, the deployed angle (rot)
     * @param top highest goal, the stowed angle (rot)
     * @param riseSeconds feeding time to rise from bottom to top (s)
     * @param wiggleAmplitude half the wiggle's height (rot); 0 for none
     * @param wiggleHz wiggle frequency (Hz)
     */
    public FeedSweep(
            double bottom, double top, double riseSeconds, double wiggleAmplitude, double wiggleHz) {
        if (top <= bottom) {
            throw new IllegalArgumentException("top must be above bottom");
        }
        if (riseSeconds <= 0 || wiggleAmplitude < 0 || wiggleHz < 0) {
            throw new IllegalArgumentException("riseSeconds > 0, wiggle values >= 0");
        }
        this.bottom = bottom;
        this.top = top;
        this.riseRate = (top - bottom) / riseSeconds;
        this.wiggleAmplitude = wiggleAmplitude;
        this.wiggleHz = wiggleHz;
        this.base = bottom;
    }

    /**
     * Start a sweep from where the arm is now (clamped to the sweep range).
     *
     * @param position current arm position (rot)
     */
    public void reset(double position) {
        base = Math.max(bottom, Math.min(top, position));
        phase = 0.0;
    }

    /** Returns true once the sweep has reached the top. */
    public boolean isFinished() {
        return base >= top;
    }

    /**
     * Advance one loop.
     *
     * @param dtSeconds loop period (s)
     * @param feeding true while balls are being fed to the shooter
     * @return the goal for this loop
     */
    public Goal update(double dtSeconds, boolean feeding) {
        double baseVelocity = 0.0;
        double wiggle = 0.0;
        double wiggleVelocity = 0.0;

        if (feeding && base < top) {
            base = base + riseRate * dtSeconds;
            if (base > top - 1e-9) {
                base = top; // snap so float rounding cannot leave the sweep a hair short
            }
            baseVelocity = base < top ? riseRate : 0.0;

            if (wiggleAmplitude > 0 && wiggleHz > 0) {
                phase = (phase + wiggleHz * dtSeconds) % 1.0;
                // Triangle wave starting at 0, going up first: 0 -> +A -> -A -> 0 over one cycle.
                double shifted = (phase + 0.25) % 1.0;
                double triangle = 1.0 - 4.0 * Math.abs(shifted - 0.5); // -1..1
                wiggle = wiggleAmplitude * triangle;
                double slope = shifted < 0.5 ? 4.0 : -4.0;
                wiggleVelocity = wiggleAmplitude * slope * wiggleHz;
            }
        }

        double position = base + wiggle;
        double velocity = baseVelocity + wiggleVelocity;
        if (position >= top) {
            position = top;
            velocity = Math.min(velocity, 0.0);
        } else if (position <= bottom) {
            position = bottom;
            velocity = Math.max(velocity, 0.0);
        }
        return new Goal(position, velocity);
    }
}
