package frc.robot.util.shooter;

/**
 * Decides, once per loop, whether the shooter feeds balls. Pure logic (plain numbers in, one
 * boolean out) so every rule is unit-tested; {@code ShooterSystem} calls {@link #update} with
 * logged measurements and the targets it computes that same loop, then sets the feeder output from
 * the result in that same loop, so no output ever runs on an older decision.
 *
 * <ul>
 *   <li><b>Allowed:</b> the shot is valid and the hub-shift window is open, or demo mode is on
 *       (demo mode skips only the window, never the validity check).
 *   <li><b>Start:</b> a burst starts only after turret, hood and flywheel have all been within
 *       their start tolerances of this loop's targets for {@code holdSeconds}. The turret is
 *       compared to the direction the shot needs (wrapped to ±180°), not to a clamped command, so a
 *       turret parked at its travel limit never counts as aimed.
 *   <li><b>Continue:</b> a burst keeps feeding while allowed and while the turret and hood stay
 *       within the wider continue tolerances. The flywheel is not checked mid-burst, because each
 *       ball pulls its speed down.
 *   <li><b>Reachable:</b> the needed direction must lie inside the turret's travel window, both to
 *       start and to continue; a turret parked at its stop just short of a target never feeds.
 *   <li>When a burst ends, the next one must earn the full hold again.
 * </ul>
 */
public final class FeedGate {
    /** Start and continue tolerances: degrees, RPM and seconds. */
    public record Tolerances(
            double turretStartDeg,
            double hoodStartDeg,
            double flywheelStartRpm,
            double turretContinueDeg,
            double hoodContinueDeg,
            double holdSeconds) {
        public Tolerances {
            if (!(turretStartDeg > 0
                    && hoodStartDeg > 0
                    && flywheelStartRpm > 0
                    && turretContinueDeg >= turretStartDeg
                    && hoodContinueDeg >= hoodStartDeg
                    && holdSeconds >= 0)) {
                throw new IllegalArgumentException("Bad feed tolerances");
            }
        }
    }

    /** One loop's inputs. Angles in degrees, speeds in RPM. */
    public record Sample(
            boolean demoMode,
            boolean shiftActive,
            boolean solutionValid,
            double turretMeasuredDeg,
            double turretAimDeg,
            boolean aimReachable,
            double hoodMeasuredDeg,
            double hoodTargetDeg,
            double flywheelMeasuredRpm,
            double flywheelTargetRpm,
            double nowSeconds) {}

    private final Tolerances tolerances;
    private boolean feeding = false;
    private double readySince = Double.NaN;
    private double lastSampleSeconds = Double.NaN;

    /**
     * Longest gap between samples (2.5 nominal 20 ms loops) that still counts as a continuous
     * hold. A longer gap means a stalled or skipped loop, so the hold starts again.
     */
    public static final double kMaxSampleGapSeconds = 0.05;

    public FeedGate(Tolerances tolerances) {
        this.tolerances = tolerances;
    }

    /** True when feeding is permitted at all (window and validity). */
    public static boolean allowed(boolean demoMode, boolean shiftActive, boolean solutionValid) {
        return (demoMode || shiftActive) && solutionValid;
    }

    /**
     * True when {@code aimDeg} (any wrap) lies inside the travel window [{@code minDeg}, {@code
     * maxDeg}] for some representation {@code aimDeg + 360k}.
     */
    public static boolean reachable(double aimDeg, double minDeg, double maxDeg) {
        return !Double.isNaN(inWindowEquivalent(aimDeg, minDeg, maxDeg));
    }

    /**
     * The representation {@code aimDeg + 360k} that lies in [{@code minDeg}, {@code maxDeg}], or NaN
     * when there is none (or {@code aimDeg} is not finite). It is measured from the window's lower
     * bound, so windows that do not straddle 0 (e.g. [270, 515]) wrap correctly, and a window wider
     * than 360 degrees returns the representation nearest its lower bound.
     */
    public static double inWindowEquivalent(double aimDeg, double minDeg, double maxDeg) {
        if (!Double.isFinite(aimDeg) || !Double.isFinite(minDeg) || !Double.isFinite(maxDeg)) {
            return Double.NaN;
        }
        double c = minDeg + ((aimDeg - minDeg) % 360.0 + 360.0) % 360.0;
        return c <= maxDeg ? c : Double.NaN;
    }

    /** Shortest signed difference {@code measured − target} in degrees, in [−180, 180). */
    public static double angleErrorDeg(double measuredDeg, double targetDeg) {
        double e = (measuredDeg - targetDeg) % 360.0;
        if (e >= 180.0) e -= 360.0;
        if (e < -180.0) e += 360.0;
        return e;
    }

    /** Advances one loop and returns whether the feeder should run this loop. */
    public boolean update(Sample s) {
        boolean allowed = allowed(s.demoMode(), s.shiftActive(), s.solutionValid());
        double turretErr = angleErrorDeg(s.turretMeasuredDeg(), s.turretAimDeg());
        double hoodErr = s.hoodMeasuredDeg() - s.hoodTargetDeg();
        double flywheelErr = s.flywheelMeasuredRpm() - s.flywheelTargetRpm();
        double gap = s.nowSeconds() - lastSampleSeconds;
        boolean continuous = Double.isFinite(gap) && gap >= 0 && gap <= kMaxSampleGapSeconds + 1e-9;
        lastSampleSeconds = s.nowSeconds();

        if (feeding && !continuous) {
            // A stalled loop: tracking during the gap is unknown, so end the burst and make it
            // re-earn the full start hold from this sample.
            feeding = false;
            readySince = Double.NaN;
        }

        if (feeding) {
            feeding =
                    allowed
                            && s.aimReachable()
                            && within(turretErr, tolerances.turretContinueDeg())
                            && within(hoodErr, tolerances.hoodContinueDeg());
            if (!feeding) {
                readySince = Double.NaN;
            }
            return feeding;
        }

        boolean ready =
                allowed
                        && s.aimReachable()
                        && Double.isFinite(s.nowSeconds())
                        && within(turretErr, tolerances.turretStartDeg())
                        && within(hoodErr, tolerances.hoodStartDeg())
                        && within(flywheelErr, tolerances.flywheelStartRpm());
        if (!ready) {
            readySince = Double.NaN;
            return false;
        }
        if (Double.isNaN(readySince) || !continuous) {
            // First ready loop, or the loop stalled: readiness only counts from here.
            readySince = s.nowSeconds();
        }
        // Small slack so a hold of exactly N loop periods is not lost to rounding.
        feeding = s.nowSeconds() - readySince >= tolerances.holdSeconds() - 1e-9;
        return feeding;
    }

    /** True while a burst is in progress. */
    public boolean isFeeding() {
        return feeding;
    }

    /** Ends any burst and forgets any readiness hold (call when the shooting command starts). */
    public void reset() {
        feeding = false;
        readySince = Double.NaN;
        lastSampleSeconds = Double.NaN;
    }

    private static boolean within(double error, double tolerance) {
        return Double.isFinite(error) && Math.abs(error) <= tolerance;
    }
}
