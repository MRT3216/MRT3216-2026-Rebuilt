package frc.robot.util.control;

import java.util.List;

/**
 * Works out a turret's motor gains from a recording of voltage and position.
 *
 * <p>It runs a simple motor model with the recorded voltages, compares the model's position with
 * the measured one, and adjusts five numbers until they agree: friction (kS), speed gain (kV),
 * acceleration gain (kA), the delay between a voltage and its effect showing in the encoder, and
 * the extra voltage needed to break loose from rest. Only positions are used, because the SPARK
 * filters its velocity reading and that would look like extra delay.
 *
 * <p>Call {@link #step()} a few times per robot loop until it returns true. Each call runs the
 * model once, so the fit never holds up a loop. Pure math with no hardware, for a mechanism without
 * gravity (a turret).
 */
public final class MotionFit {
    /**
     * One recorded move that starts from rest.
     *
     * @param position measured position at the start of each loop (rot)
     * @param volts voltage applied from that loop to the next (V)
     */
    public record Segment(double[] position, double[] volts) {
        public Segment {
            if (position.length != volts.length || position.length < 2) {
                throw new IllegalArgumentException("need equal lengths of at least 2");
            }
        }
    }

    /**
     * The measured numbers.
     *
     * @param kS friction while moving (V)
     * @param kV speed gain (V per rot/s)
     * @param kA acceleration gain (V per rot/s^2)
     * @param delaySeconds time from a voltage command to its effect in the position reading (s)
     * @param breakawayVolts voltage that starts it moving from rest (V)
     * @param rmsError typical difference between the model and the measurement (rot)
     */
    public record Result(
            double kS,
            double kV,
            double kA,
            double delaySeconds,
            double breakawayVolts,
            double rmsError) {
        /** How long the mechanism takes to answer a voltage: motor time constant plus delay (s). */
        public double lagSeconds() {
            return kA / kV + delaySeconds;
        }

        /**
         * A cautious starting kP (V per rot). It is the "SIMC" rule for a motor that answers late, kV /
         * (2 * lag), counting half a loop more because each voltage is held for a whole loop. More
         * delay means a lower kP.
         */
        public double suggestedP(double loopSeconds) {
            return kV / (2.0 * (lagSeconds() + loopSeconds / 2.0));
        }
    }

    private static final int kParameters = 5;
    private static final int kSubsteps = 10;
    private static final int kMaxSteps = 90;
    private static final double[] kLow = {0.0, 0.05, 0.002, 0.0, 0.0};
    private static final double[] kHigh = {6.0, 50.0, 5.0, 0.12, 6.0};
    /** How far each number is moved to see its effect. */
    private static final double[] kNudge = {0.01, 0.02, 0.002, 0.002, 0.05};

    private final List<Segment> segments;
    private final double dt;
    private final int samples;

    private double[] parameters;
    private double[] residual;
    private double cost;
    private final double[][] slopes = new double[kParameters][];
    private int nextSlope = 0;
    private double damping = 1e-3;
    private int steps = 0;
    private int smallGains = 0;
    private boolean done = false;

    /**
     * @param segments recorded moves
     * @param dtSeconds loop period of the recording (s)
     * @param guessV starting guess for kV (V per rot/s)
     * @param guessA starting guess for kA (V per rot/s^2)
     */
    public MotionFit(List<Segment> segments, double dtSeconds, double guessV, double guessA) {
        if (segments.isEmpty()) {
            throw new IllegalArgumentException("nothing recorded");
        }
        this.segments = List.copyOf(segments);
        this.dt = dtSeconds;
        this.samples = segments.stream().mapToInt(s -> s.position().length).sum();
        this.parameters = new double[] {0.2, guessV, guessA, 0.02, 0.25};
        this.residual = residuals(parameters);
        this.cost = sumOfSquares(residual);
    }

    /**
     * Do one piece of the work (one run of the model).
     *
     * @return true when the fit is finished
     */
    public boolean step() {
        if (done) {
            return true;
        }
        if (++steps > kMaxSteps) {
            done = true;
            return true;
        }
        if (nextSlope < kParameters) {
            double[] nudged = parameters.clone();
            nudged[nextSlope] += kNudge[nextSlope];
            double[] changed = residuals(nudged);
            for (int i = 0; i < samples; i++) {
                changed[i] = (changed[i] - residual[i]) / kNudge[nextSlope];
            }
            slopes[nextSlope++] = changed;
            return false;
        }

        double[] trial = parameters.clone();
        double[] change = solve();
        for (int i = 0; i < kParameters; i++) {
            trial[i] = Math.max(kLow[i], Math.min(kHigh[i], trial[i] + change[i]));
        }
        double[] trialResidual = residuals(trial);
        double trialCost = sumOfSquares(trialResidual);
        if (trialCost < cost) {
            smallGains = cost - trialCost < 1e-3 * cost ? smallGains + 1 : 0;
            parameters = trial;
            residual = trialResidual;
            cost = trialCost;
            damping = Math.max(1e-6, damping / 5.0);
            nextSlope = 0;
        } else {
            damping *= 5.0;
            smallGains++;
        }
        done = smallGains >= 3;
        return done;
    }

    /** Returns the best numbers so far. */
    public Result result() {
        return new Result(
                parameters[0],
                parameters[1],
                parameters[2],
                parameters[3],
                Math.max(parameters[0], parameters[4]),
                Math.sqrt(cost / samples));
    }

    /** Model position minus measured position, for every sample of every move. */
    private double[] residuals(double[] p) {
        double kS = p[0];
        double kV = p[1];
        double kA = p[2];
        double delay = p[3];
        double breakaway = Math.max(kS, p[4]);
        double h = dt / kSubsteps;
        double decay = Math.exp(-kV * h / kA);
        double[] out = new double[samples];
        int index = 0;
        for (Segment segment : segments) {
            int n = segment.position().length;
            double[] path = new double[n * kSubsteps + 1];
            double start = segment.position()[0];
            double position = start;
            double velocity = 0.0;
            path[0] = start;
            for (int k = 0; k < n; k++) {
                double volts = segment.volts()[k];
                for (int i = 1; i <= kSubsteps; i++) {
                    double next = 0.0;
                    double direction = velocity != 0.0 ? Math.signum(velocity) : Math.signum(volts);
                    if (velocity != 0.0 || Math.abs(volts) > breakaway) {
                        double steady = (volts - kS * direction) / kV;
                        next = steady + (velocity - steady) * decay;
                        if (next * direction < 0.0) {
                            next = 0.0; // friction stops it; it never pushes it backwards
                        }
                    }
                    position += 0.5 * (velocity + next) * h;
                    velocity = next;
                    path[k * kSubsteps + i] = position;
                }
            }
            for (int k = 0; k < n; k++) {
                double at = Math.max(0.0, (k * dt - delay) / h);
                int before = (int) at;
                double model =
                        path[before]
                                + (at - before) * (path[Math.min(before + 1, path.length - 1)] - path[before]);
                out[index++] = model - segment.position()[k];
            }
        }
        return out;
    }

    /** Damped least-squares step from the current slopes. */
    private double[] solve() {
        double[][] a = new double[kParameters][kParameters + 1];
        for (int row = 0; row < kParameters; row++) {
            for (int col = 0; col < kParameters; col++) {
                a[row][col] = dot(slopes[row], slopes[col]);
            }
            a[row][row] = a[row][row] * (1.0 + damping) + 1e-12;
            a[row][kParameters] = -dot(slopes[row], residual);
        }
        // Gaussian elimination. The diagonal is made positive above, so no pivoting is needed.
        for (int pivot = 0; pivot < kParameters; pivot++) {
            for (int row = pivot + 1; row < kParameters; row++) {
                double factor = a[row][pivot] / a[pivot][pivot];
                for (int col = pivot; col <= kParameters; col++) {
                    a[row][col] -= factor * a[pivot][col];
                }
            }
        }
        double[] x = new double[kParameters];
        for (int row = kParameters - 1; row >= 0; row--) {
            double sum = a[row][kParameters];
            for (int col = row + 1; col < kParameters; col++) {
                sum -= a[row][col] * x[col];
            }
            x[row] = sum / a[row][row];
        }
        return x;
    }

    private static double dot(double[] a, double[] b) {
        double sum = 0.0;
        for (int i = 0; i < a.length; i++) {
            sum += a[i] * b[i];
        }
        return sum;
    }

    private static double sumOfSquares(double[] values) {
        return dot(values, values);
    }
}
