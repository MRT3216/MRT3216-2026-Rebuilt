package frc.robot.util.shooter;

/**
 * Decides when the shooter may feed balls. Pure logic (plain numbers in, booleans out) so every
 * rule is unit-tested; {@code ShooterSystem} feeds it logged inputs each loop.
 *
 * <ul>
 *   <li><b>Allowed:</b> the shot is valid and the hub-shift window is open, or demo mode is on
 *       (demo mode skips only the window, never the validity check).
 *   <li><b>Start:</b> a burst starts only after turret, hood and flywheel have all been within
 *       their start tolerances of <em>this shot's</em> targets for {@code holdSeconds}.
 *   <li><b>Continue:</b> a burst keeps feeding while allowed and while the turret and hood stay
 *       within the wider continue tolerances. The flywheel is not checked mid-burst, because each
 *       ball pulls its speed down.
 *   <li>Each new burst must earn readiness again: call {@link #reset()} before waiting.
 * </ul>
 */
public final class FeedGate {
    /** Start and continue tolerances; errors are absolute values in degrees and RPM. */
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

    private final Tolerances tolerances;
    private double readySince = Double.NaN;

    public FeedGate(Tolerances tolerances) {
        this.tolerances = tolerances;
    }

    /** True when feeding is permitted at all (window and validity). */
    public static boolean allowed(boolean demoMode, boolean shiftActive, boolean solutionValid) {
        return (demoMode || shiftActive) && solutionValid;
    }

    /** True when every mechanism is inside its start tolerance (instantaneous, no hold). */
    public boolean mechanismsReady(double turretErrDeg, double hoodErrDeg, double flywheelErrRpm) {
        return within(turretErrDeg, tolerances.turretStartDeg())
                && within(hoodErrDeg, tolerances.hoodStartDeg())
                && within(flywheelErrRpm, tolerances.flywheelStartRpm());
    }

    /**
     * Call every loop while waiting to start a burst. Returns true once allowed and ready have
     * held together for {@code holdSeconds}; any loop that is not ready restarts the hold.
     */
    public boolean canStart(boolean allowed, boolean ready, double nowSeconds) {
        if (!allowed || !ready || !Double.isFinite(nowSeconds)) {
            readySince = Double.NaN;
            return false;
        }
        if (Double.isNaN(readySince)) {
            readySince = nowSeconds;
        }
        // Small slack so a hold of exactly N loop periods is not lost to rounding.
        return nowSeconds - readySince >= tolerances.holdSeconds() - 1e-9;
    }

    /** Call every loop during a burst. False ends the burst. */
    public boolean canContinue(boolean allowed, double turretErrDeg, double hoodErrDeg) {
        return allowed
                && within(turretErrDeg, tolerances.turretContinueDeg())
                && within(hoodErrDeg, tolerances.hoodContinueDeg());
    }

    /** Forget any readiness hold, so the next burst must earn it again. */
    public void reset() {
        readySince = Double.NaN;
    }

    private static boolean within(double error, double tolerance) {
        return Double.isFinite(error) && Math.abs(error) <= tolerance;
    }
}
