package frc.robot.subsystems.shooter;

/** When the profiled turret controller may trust the turret's boot position. */
public final class TurretPositionTrust {
    private TurretPositionTrust() {}

    /**
     * On the robot, the boot position is trusted only after a successful CRT solve (or with CRT
     * turned off); a failed solve means the profiled controller commands 0 V. Sim has no absolute
     * encoders, so the solve always fails there, but the sim turret starts exactly at {@code
     * kStartingPosition}, so sim trusts it.
     */
    public static boolean trustStartingPosition(
            boolean crtEnabled, boolean crtSolved, boolean simulation) {
        return !crtEnabled || crtSolved || simulation;
    }
}
