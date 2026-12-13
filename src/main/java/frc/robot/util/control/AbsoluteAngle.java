package frc.robot.util.control;

/** Helpers for turning a 0-1 rotation absolute encoder reading into a mechanism angle. */
public final class AbsoluteAngle {
    private AbsoluteAngle() {}

    /**
     * Convert a raw absolute encoder reading to a mechanism angle centered on zero.
     *
     * <p>The result is in [-0.5, 0.5) rotations, so the encoder's rollover sits half a turn away from
     * the zero point instead of at it. For the intake pivot (zero = deployed, travel about -20 deg to
     * +134 deg) that keeps the rollover outside the travel, which a plain 0-1 reading with the zero
     * at the deploy stop does not.
     *
     * @param rawRotations encoder reading, 0 to 1 rotation
     * @param zeroRotations raw reading at the mechanism's zero
     * @param inverted true if the encoder counts opposite to the mechanism's positive direction
     * @return mechanism angle in rotations, in [-0.5, 0.5)
     */
    public static double centered(double rawRotations, double zeroRotations, boolean inverted) {
        double relative = rawRotations - zeroRotations;
        if (inverted) {
            relative = -relative;
        }
        return relative - Math.floor(relative + 0.5);
    }
}
