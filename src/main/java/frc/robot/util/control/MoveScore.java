package frc.robot.util.control;

/**
 * Scores one move of a mechanism: how far it went past the target, how long it took to stay on
 * target after the planned move ended, how far off it stopped, and whether it was still shaking.
 * Pure math; positions in degrees.
 */
public final class MoveScore {
    /** Inside this many degrees counts as on target. */
    public static final double kOnTargetDeg = 1.0;

    /** Final error and wobble are taken from this much time at the end of the move (s). */
    private static final double kEndSeconds = 0.4;

    private final double goalDeg;
    private final double direction;
    private final double planSeconds;
    private final double endStart;

    private double overshootDeg = 0.0;
    private double lastOffTarget = 0.0;
    private double endLow = Double.POSITIVE_INFINITY;
    private double endHigh = Double.NEGATIVE_INFINITY;
    private double endSum = 0.0;
    private int endCount = 0;

    /**
     * @param startDeg position at the start of the move
     * @param goalDeg target
     * @param planSeconds how long the planned move takes
     * @param totalSeconds how long the move is watched for
     */
    public MoveScore(double startDeg, double goalDeg, double planSeconds, double totalSeconds) {
        this.goalDeg = goalDeg;
        this.direction = Math.signum(goalDeg - startDeg);
        this.planSeconds = planSeconds;
        this.endStart = totalSeconds - kEndSeconds;
    }

    /** Record the position at a time since the move started. */
    public void add(double seconds, double positionDeg) {
        double error = positionDeg - goalDeg;
        overshootDeg = Math.max(overshootDeg, direction * error);
        if (Math.abs(error) > kOnTargetDeg) {
            lastOffTarget = seconds;
        }
        if (seconds >= endStart) {
            endLow = Math.min(endLow, positionDeg);
            endHigh = Math.max(endHigh, positionDeg);
            endSum += error;
            endCount++;
        }
    }

    /** The score so far. */
    public Score score() {
        return new Score(
                overshootDeg,
                Math.max(0.0, lastOffTarget - planSeconds),
                endCount == 0 ? 0.0 : Math.abs(endSum / endCount),
                endCount == 0 ? 0.0 : endHigh - endLow);
    }

    /**
     * Result of one move, or the worst of several.
     *
     * @param overshootDeg farthest past the target
     * @param settleSeconds time after the planned end until it stays within {@link #kOnTargetDeg}
     * @param finalErrorDeg average distance from the target at the end
     * @param wobbleDeg how much it still moved at the end, peak to peak
     */
    public record Score(
            double overshootDeg, double settleSeconds, double finalErrorDeg, double wobbleDeg) {
        /** The worst of each number. */
        public Score worst(Score other) {
            return new Score(
                    Math.max(overshootDeg, other.overshootDeg),
                    Math.max(settleSeconds, other.settleSeconds),
                    Math.max(finalErrorDeg, other.finalErrorDeg),
                    Math.max(wobbleDeg, other.wobbleDeg));
        }

        /**
         * What to change next, most important first. Shaking comes from too much kP, or from a kS above
         * the real friction, which kicks the mechanism back and forth. Going past the target without
         * shaking comes from the plan asking for a faster stop than a late sensor reading can follow,
         * so that is fixed with less acceleration and hardly by kP.
         *
         * @param accelerationUsed acceleration of the moves that were scored (deg/s^2)
         * @param kSUsed kS of the moves that were scored (V)
         * @param kSMeasured measured friction (V), or NaN if it was not measured
         */
        public String advice(double accelerationUsed, double kSUsed, double kSMeasured) {
            if (wobbleDeg > 1.0) {
                return kSUsed > kSMeasured + 0.1 // false for NaN
                        ? "Shaking: lower kS to the suggested one"
                        : "Shaking: lower kP";
            }
            if (overshootDeg > 2.0) {
                return String.format("Overshoots: try MaxAccel %.0f", accelerationUsed / 2.0);
            }
            if (finalErrorDeg > kOnTargetDeg) {
                return "Stops off target: raise kP";
            }
            if (settleSeconds > 0.3) {
                return "Slow to settle: raise kP";
            }
            return "Good";
        }

        /** True when nothing needs changing. */
        public boolean isGood() {
            return advice(1.0, 0.0, 0.0).equals("Good");
        }
    }

    /** Time a trapezoid move takes (same units for distance, speed and acceleration). */
    public static double planSeconds(double distance, double maxVelocity, double maxAcceleration) {
        double d = Math.abs(distance);
        double rampDistance = maxVelocity * maxVelocity / maxAcceleration;
        return d < rampDistance
                ? 2.0 * Math.sqrt(d / maxAcceleration)
                : d / maxVelocity + maxVelocity / maxAcceleration;
    }
}
