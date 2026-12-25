package frc.robot.util;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.constants.Constants;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/**
 * Demo-bot safety switches in one place. Demo mode caps drive speed, and the shooter only fires
 * after the driver deliberately arms it (Back button); disabling the robot disarms it.
 */
public final class DemoMode {
    private DemoMode() {}

    /** Drive speed modes: fraction of full speed, and how fast the robot may speed up. */
    public enum SpeedMode {
        SLOW(0.3, 2.0),
        NORMAL(0.5, 3.0),
        FAST(0.8, 4.0);

        public final double scalar;
        /** Max rate of change of commanded speed while speeding up, in fractions of full speed per s. */
        public final double accelPerSec;

        SpeedMode(double scalar, double accelPerSec) {
            this.scalar = scalar;
            this.accelPerSec = accelPerSec;
        }
    }

    /** Battery voltage at or above which no sag cap applies. */
    static final double kFullSpeedVolts = 10.5;
    /** Battery voltage at or below which the sag cap is at its minimum. */
    static final double kMinSpeedVolts = 9.0;
    /** Smallest fraction of the mode speed allowed when the battery is sagging. */
    static final double kMinBatteryScale = 0.6;

    private static final LoggedNetworkBoolean enabled = new LoggedNetworkBoolean("Demo/Enabled", true);
    /** FAST is locked out unless this dashboard switch is on. */
    private static final LoggedNetworkBoolean allowFast =
            new LoggedNetworkBoolean("Demo/AllowFast", false);

    /**
     * No shooting and no arming for this long after the robot code starts, in seconds. About 3 s after
     * its start, CTRE's Phoenix 6 library (26.3.0) can bring back an old motor request if the code
     * changes the kind of request at that moment, and the flywheel could then ignore its stop.
     */
    static final double kStartupWaitSeconds = 10.0;

    /** Time of the first robot loop; NaN until then, which also counts as waiting. */
    private static double firstLoopSeconds = Double.NaN;

    private static boolean shooterArmed = false;
    private static SpeedMode speedMode = SpeedMode.NORMAL;

    public static boolean isEnabled() {
        return enabled.get();
    }

    /** The speed mode in effect: FAST falls back to NORMAL while the dashboard switch is off. */
    public static SpeedMode speedMode() {
        // Closing the FAST gate drops the stored selection too, so reopening it later does not bring
        // 80% back without another X press.
        SpeedMode revoked = revokeFast(speedMode, fastAllowed());
        if (revoked != speedMode) {
            speedMode = revoked;
            Logger.recordOutput("Demo/SpeedMode", speedMode.name());
        }
        return speedMode;
    }

    private static Boolean allowFastOverride = null;

    private static boolean fastAllowed() {
        return allowFastOverride != null ? allowFastOverride : allowFast.get();
    }

    /** Test hook: force the FAST gate open or closed; null goes back to the dashboard switch. */
    static void setFastGateForTest(Boolean open) {
        allowFastOverride = open;
    }

    /**
     * Called every robot loop, enabled or not: starts the start-up wait on the first one, and drops
     * FAST when its gate closes even if nothing is driving.
     */
    public static void periodic() {
        if (Double.isNaN(firstLoopSeconds)) {
            firstLoopSeconds = Timer.getTimestamp();
        }
        Logger.recordOutput("Demo/StartupWait", !startupWaitOver());
        speedMode();
    }

    /** FAST is dropped to NORMAL while the gate is closed (pure, for tests). */
    static SpeedMode revokeFast(SpeedMode stored, boolean fastAllowed) {
        return stored == SpeedMode.FAST && !fastAllowed ? SpeedMode.NORMAL : stored;
    }

    /** X button: SLOW and NORMAL toggle; with Demo/AllowFast on, SLOW, NORMAL, FAST cycle. */
    public static void cycleSpeedMode() {
        speedMode = nextSpeedMode(speedMode(), fastAllowed());
        Logger.recordOutput("Demo/SpeedMode", speedMode.name());
    }

    /** Next mode in the cycle (pure, for tests). */
    static SpeedMode nextSpeedMode(SpeedMode current, boolean fastAllowed) {
        return switch (current) {
            case SLOW -> SpeedMode.NORMAL;
            case NORMAL -> fastAllowed ? SpeedMode.FAST : SpeedMode.SLOW;
            case FAST -> SpeedMode.SLOW;
        };
    }

    /**
     * Drive speed multiplier: the speed mode's fraction, reduced when the battery sags; 1.0 when demo
     * mode is off.
     */
    public static double speedScalar() {
        if (!isEnabled()) return 1.0;
        return scalarFor(speedMode(), RobotController.getBatteryVoltage());
    }

    /** Speed-up limit for the current mode (fraction of full speed per second); huge when demo is off. */
    public static double accelPerSec() {
        return isEnabled() ? speedMode().accelPerSec : Double.MAX_VALUE;
    }

    /**
     * Scale for a sagging battery: 1.0 at or above {@link #kFullSpeedVolts}, falling linearly to
     * {@link #kMinBatteryScale} at {@link #kMinSpeedVolts}. A reading of 0 or less (no battery, sim)
     * means unknown and does not slow the robot.
     */
    static double batteryScale(double volts) {
        // A garbage reading (NaN or infinite) is treated as the worst case, never as "no limit".
        if (!Double.isFinite(volts)) return kMinBatteryScale;
        if (volts <= 0.0) return 1.0;
        double t = MathUtil.inverseInterpolate(kMinSpeedVolts, kFullSpeedVolts, volts);
        return MathUtil.interpolate(kMinBatteryScale, 1.0, MathUtil.clamp(t, 0.0, 1.0));
    }

    /** The drive request after the demo limits: field-relative fractions of full speed, and rad/s. */
    public record ShapedDrive(Translation2d linear, double omega) {}

    /**
     * Apply the demo limits to this loop's drive request: speed-up limit on translation and a turn
     * cap, both for the mode in effect. Logs the effective mode every loop.
     */
    public static ShapedDrive shapeDrive(
            Translation2d previous, Translation2d linear, double omega, double maxAngularSpeed) {
        // One battery sample feeds both the log and the limit that is applied.
        double scalar = speedScalar();
        Logger.recordOutput("Demo/SpeedMode", speedMode().name());
        Logger.recordOutput("Demo/SpeedScalar", scalar);
        return shapeDrive(
                previous,
                linear,
                omega,
                maxAngularSpeed,
                isEnabled(),
                accelPerSec() * Constants.loopPeriodSecs,
                scalar);
    }

    /** Pure version of {@link #shapeDrive(Translation2d, Translation2d, double, double)}. */
    static ShapedDrive shapeDrive(
            Translation2d previous,
            Translation2d linear,
            double omega,
            double maxAngularSpeed,
            boolean demoOn,
            double maxDeltaPerLoop,
            double scalar) {
        if (!demoOn) {
            // Demo mode off: the request passes through untouched.
            return new ShapedDrive(linear, omega);
        }
        Translation2d safeLinear =
                Double.isFinite(linear.getX()) && Double.isFinite(linear.getY())
                        ? linear
                        : Translation2d.kZero;
        // The previous command can be non-finite if demo mode was off (requests pass through
        // untouched there); start the limiter from standstill instead of propagating it.
        Translation2d safePrevious =
                Double.isFinite(previous.getX()) && Double.isFinite(previous.getY())
                        ? previous
                        : Translation2d.kZero;
        Translation2d limited = limitSpeedUp(safePrevious, safeLinear, maxDeltaPerLoop);
        return new ShapedDrive(limited, capTurnRate(omega, maxAngularSpeed, demoOn, scalar));
    }

    /** Speed scalar for a mode and battery voltage (the pure core of {@link #speedScalar()}). */
    static double scalarFor(SpeedMode mode, double volts) {
        return mode.scalar * batteryScale(volts);
    }

    static double capTurnRate(double omega, double maxAngularSpeed, boolean demoOn, double scalar) {
        if (!demoOn) return omega;
        if (!Double.isFinite(omega)) return 0.0;
        double max = maxAngularSpeed * (Double.isFinite(scalar) ? scalar : 0.0);
        return MathUtil.clamp(omega, -max, max);
    }

    /**
     * Limit how fast the commanded velocity may grow. Slowing down is never limited, so the robot
     * can still stop at once.
     *
     * @param previous the velocity commanded last loop (fractions of full speed)
     * @param target the velocity the driver now asks for
     * @param maxDeltaPerLoop largest allowed growth in speed this loop
     */
    public static Translation2d limitSpeedUp(
            Translation2d previous, Translation2d target, double maxDeltaPerLoop) {
        // Start from the part of the old velocity that points along the new request (never
        // negative) and limit the speed-up from there, along the new direction. Slowing in the same
        // direction is immediate; a sideways or reversed request starts from standstill. This is
        // continuous in the request direction, so there is no jump at 90 degrees.
        double targetSpeed = target.getNorm();
        if (targetSpeed <= 1e-9) return target;
        Translation2d direction = target.div(targetSpeed);
        double along = Math.max(0.0, previous.getX() * direction.getX() + previous.getY() * direction.getY());
        if (targetSpeed <= along + maxDeltaPerLoop) return target;
        return direction.times(along + maxDeltaPerLoop);
    }

    /** Test hook: set the stored mode without going through the dashboard gate. */
    static void setStoredSpeedModeForTest(SpeedMode mode) {
        speedMode = mode;
    }

    /** The stale-tag rumble: shooter armed (not just allowed), a held target, not seen for 2 s. */
    public static boolean staleTagWarning(boolean armed, boolean hasTarget, boolean seenRecently) {
        return armed && hasTarget && !seenRecently;
    }

    public static boolean isShooterArmed() {
        return shooterArmed;
    }

    /** True once the robot code has run for {@link #kStartupWaitSeconds}. */
    static boolean startupWaitOver() {
        // A comparison with NaN is false, so shooting stays blocked if the wait never started.
        return Timer.getTimestamp() - firstLoopSeconds >= kStartupWaitSeconds;
    }

    /** Test hook: as after a restart of the robot code, before its first loop. */
    static void restartForTest() {
        firstLoopSeconds = Double.NaN;
        shooterArmed = false;
    }

    /**
     * Shooting is allowed when demo mode is off, or the driver has armed the shooter. Never during the
     * wait after the code starts, with demo mode on or off.
     */
    public static boolean canShoot() {
        return startupWaitOver() && (!isEnabled() || shooterArmed);
    }

    public static void toggleArmed() {
        setArmed(!shooterArmed);
    }

    /** Called from {@code Robot.disabledInit()}: every disable drops the arm. */
    public static void onDisable() {
        setArmed(false);
        speedMode = SpeedMode.NORMAL;
        ManualShotPresets.onDisable();
        Logger.recordOutput("Demo/SpeedMode", speedMode.name());
    }

    /** Arms or disarms the shooter. Arming is refused during the wait after the code starts. */
    public static void setArmed(boolean armed) {
        shooterArmed = armed && startupWaitOver();
        Logger.recordOutput("Demo/ShooterArmed", shooterArmed);
    }
}
