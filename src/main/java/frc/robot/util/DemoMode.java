package frc.robot.util;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/**
 * Demo-bot safety switches in one place. Demo mode caps drive speed, and the shooter only fires
 * after the driver deliberately arms it (Back button); disabling the robot disarms it.
 */
public final class DemoMode {
    private DemoMode() {}

    /** Fraction of full drive speed allowed while demo mode is on. */
    public static final double kSpeedScalar = 0.5;

    private static final LoggedNetworkBoolean enabled = new LoggedNetworkBoolean("Demo/Enabled", true);
    private static boolean shooterArmed = false;

    public static boolean isEnabled() {
        return enabled.get();
    }

    /** Drive speed multiplier: {@link #kSpeedScalar} in demo mode, 1.0 otherwise. */
    public static double speedScalar() {
        return isEnabled() ? kSpeedScalar : 1.0;
    }

    /** The stale-tag rumble: shooter armed (not just allowed), a held target, not seen for 2 s. */
    public static boolean staleTagWarning(boolean armed, boolean hasTarget, boolean seenRecently) {
        return armed && hasTarget && !seenRecently;
    }

    public static boolean isShooterArmed() {
        return shooterArmed;
    }

    /** Shooting is allowed when demo mode is off, or the driver has armed the shooter. */
    public static boolean canShoot() {
        return !isEnabled() || shooterArmed;
    }

    public static void toggleArmed() {
        setArmed(!shooterArmed);
    }

    /** Called from {@code Robot.disabledInit()}: every disable drops the arm. */
    public static void onDisable() {
        setArmed(false);
    }

    public static void setArmed(boolean armed) {
        shooterArmed = armed;
        Logger.recordOutput("Demo/ShooterArmed", armed);
    }
}
