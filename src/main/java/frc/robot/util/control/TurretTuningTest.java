package frc.robot.util.control;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

/**
 * The steps of the turret tuning test, one robot loop at a time. The subsystem gives it the
 * measured position and does what it returns: stop, apply a voltage, or move to a goal.
 *
 * <ol>
 *   <li><b>Measure:</b> three slow voltage ramps across the travel and four short steps, then
 *       {@link MotionFit} works out the gains.
 *   <li><b>Set moves:</b> the same four moves every time with the gains in use, scored by {@link
 *       MoveScore}.
 * </ol>
 *
 * <p>It stops itself if the turret does not move, moves the wrong way, stops partway or leaves its
 * travel. It never changes a gain. Pure logic with no hardware; positions in degrees.
 */
public final class TurretTuningTest {
    /** Which parts to run. */
    public enum Mode {
        MEASURE_AND_MOVES,
        MEASURE,
        MOVES
    }

    /** What the subsystem should do this loop. */
    public enum Kind {
        STOP,
        VOLTS,
        GOAL
    }

    /**
     * @param kind what to do
     * @param value volts for VOLTS, degrees for GOAL
     */
    public record Action(Kind kind, double value) {}

    /**
     * @param minDeg lowest allowed position
     * @param maxDeg highest allowed position
     * @param testVolts largest voltage used while measuring (V)
     * @param loopSeconds loop period (s)
     * @param guessV starting guess for kV (V per rot/s)
     * @param guessA starting guess for kA (V per rot/s^2)
     */
    public record Config(
            double minDeg,
            double maxDeg,
            double testVolts,
            double loopSeconds,
            double guessV,
            double guessA) {}

    static final double kRampVoltsPerSecond = 0.75;
    static final double kStepSeconds = 0.5;
    /** Measuring turns around this far inside the travel limits. */
    static final double kMarginDeg = 12.0;

    private static final double kRestSeconds = 0.3;
    private static final double kBrakeSeconds = 0.3;
    /** Loops at rest kept at the start of each recording. */
    private static final int kLeadLoops = 5;

    private static final int kFitStepsPerLoop = 2;
    /** A worse match than this between model and measurement is not trusted. */
    static final double kMaxFitErrorDeg = 2.0;

    private static final double kSettleWatchSeconds = 1.2;
    /** First goal gets the turret to a known start and is not scored. */
    static final double[] kGoalsDeg = {0.0, 45.0, -45.0, 90.0, 0.0};

    /** No movement for this long, while being driven, stops the test. */
    private static final double kStuckSeconds = 0.4;

    /** In a set move, farther from the goal than this is more than a gain that needs tuning. */
    private static final double kFarFromGoalDeg = 10.0;

    private static final int[] kDriveDirections = {-1, 1, -1, 1, -1, 1, -1};
    private static final int kRamps = 3;

    private enum Phase {
        IDLE,
        REST,
        DRIVE,
        BRAKE,
        FIT,
        MOVE
    }

    private static final Action kStop = new Action(Kind.STOP, 0.0);

    private final Config config;

    private Phase phase = Phase.IDLE;
    private Mode mode = Mode.MOVES;
    private double phaseTime = 0.0;
    private int drive = 0;
    private int move = 0;
    private double driveStart = 0.0;
    private double lastProgressPosition = 0.0;
    private double lastProgressTime = 0.0;
    private double previousPosition = 0.0;
    private double moveVelocityDeg = 100.0;
    private double moveAccelerationDeg = 1000.0;
    private double movePlanSeconds = 0.0;
    private double moveStartError = 0.0;

    private final List<Double> positions = new ArrayList<>();
    private final List<Double> volts = new ArrayList<>();
    private final List<MotionFit.Segment> segments = new ArrayList<>();
    private MotionFit fit = null;
    private MoveScore score = null;
    private MoveScore.Score worst = null;

    private String status = "Not run yet";
    private boolean failed = false;
    private MotionFit.Result measured = null;
    private MoveScore.Score lastScore = null;

    public TurretTuningTest(Config config) {
        this.config = config;
    }

    /**
     * Start from the beginning. Results of the part that is about to run are cleared, so an old
     * result is never mistaken for a new one.
     *
     * @param mode which parts to run
     * @param moveVelocityDeg profile speed the set moves will use (deg/s)
     * @param moveAccelerationDeg profile acceleration the set moves will use (deg/s^2)
     */
    public void start(Mode mode, double moveVelocityDeg, double moveAccelerationDeg) {
        this.mode = mode;
        this.moveVelocityDeg = moveVelocityDeg;
        this.moveAccelerationDeg = moveAccelerationDeg;
        failed = false;
        drive = 0;
        move = 0;
        worst = null;
        score = null;
        fit = null;
        segments.clear();
        positions.clear();
        volts.clear();
        if (mode != Mode.MOVES) {
            measured = null;
        }
        if (mode != Mode.MEASURE) {
            lastScore = null;
        }
        enter(mode == Mode.MOVES ? Phase.MOVE : Phase.REST);
    }

    /** The button was released, or the robot was disabled. Does nothing if the test had finished. */
    public void cancel() {
        if (isRunning()) {
            status = "Stopped early: button released or robot disabled";
            phase = Phase.IDLE;
        }
    }

    /** Stop and show why. */
    public Action fail(String reason) {
        status = "STOPPED: " + reason;
        failed = true;
        phase = Phase.IDLE;
        return kStop;
    }

    /**
     * Run one loop.
     *
     * @param positionDeg measured turret position
     * @return what to do until the next loop
     */
    public Action update(double positionDeg) {
        if (phase == Phase.IDLE) {
            return kStop;
        }
        if (!Double.isFinite(positionDeg)) {
            return fail("no position reading");
        }
        if (positionDeg < config.minDeg() - 3.0 || positionDeg > config.maxDeg() + 3.0) {
            return fail("turret is past its travel limit");
        }
        Action action =
                switch (phase) {
                    case REST -> rest(positionDeg);
                    case DRIVE -> drive(positionDeg);
                    case BRAKE -> brake(positionDeg);
                    case FIT -> fit();
                    case MOVE -> move(positionDeg);
                    case IDLE -> kStop;
                };
        previousPosition = positionDeg;
        phaseTime += config.loopSeconds();
        return action;
    }

    private void enter(Phase next) {
        phase = next;
        phaseTime = 0.0;
    }

    // ── Measuring ───────────────────────────────────────────────────────────

    private Action rest(double position) {
        status =
                String.format(
                        "Measuring %d of %d: %s",
                        drive + 1, kDriveDirections.length, drive < kRamps ? "slow ramp" : "short step");
        record(position, 0.0);
        if (positions.size() > kLeadLoops) {
            positions.remove(0);
            volts.remove(0);
        }
        if (phaseTime >= kRestSeconds) {
            enter(Phase.DRIVE);
            phaseTime = -config.loopSeconds(); // update() adds one loop: DRIVE starts at 0
            driveStart = position;
            lastProgressPosition = position;
            lastProgressTime = 0.0;
        }
        return kStop;
    }

    private Action drive(double position) {
        int direction = kDriveDirections[drive];
        boolean ramp = drive < kRamps;
        double output =
                direction
                        * (ramp
                                ? Math.min(config.testVolts(), kRampVoltsPerSecond * phaseTime)
                                : config.testVolts());
        double travelled = direction * (position - driveStart);
        if (travelled < -3.0) {
            return fail("turret moved the wrong way");
        }
        if (direction * (position - lastProgressPosition) > 0.5) {
            lastProgressPosition = position;
            lastProgressTime = phaseTime;
        }
        boolean fullVolts = Math.abs(output) >= config.testVolts() - 1e-9;
        boolean started = travelled > 2.0;
        if (phaseTime - lastProgressTime > kStuckSeconds && (started || fullVolts)) {
            return fail(
                    started
                            ? "turret stopped partway"
                            : String.format("turret did not move at %.1f V", config.testVolts()));
        }

        // Look ahead a little: it coasts for a few loops after the voltage is removed.
        double velocity = (position - previousPosition) / config.loopSeconds();
        double ahead = position + 0.06 * velocity;
        boolean atEnd =
                direction > 0
                        ? ahead >= config.maxDeg() - kMarginDeg
                        : ahead <= config.minDeg() + kMarginDeg;
        if (atEnd || (!ramp && phaseTime >= kStepSeconds)) {
            enter(Phase.BRAKE);
            output = 0.0;
        }
        record(position, output);
        return new Action(Kind.VOLTS, output);
    }

    private Action brake(double position) {
        record(position, 0.0);
        if (phaseTime >= kBrakeSeconds) {
            finishRecording();
            drive++;
            if (drive < kDriveDirections.length) {
                enter(Phase.REST);
            } else {
                fit = new MotionFit(segments, config.loopSeconds(), config.guessV(), config.guessA());
                status = "Working out the gains";
                enter(Phase.FIT);
            }
        }
        return kStop;
    }

    private void record(double positionDeg, double appliedVolts) {
        positions.add(positionDeg / 360.0);
        volts.add(appliedVolts);
    }

    private void finishRecording() {
        segments.add(
                new MotionFit.Segment(
                        positions.stream().mapToDouble(Double::doubleValue).toArray(),
                        volts.stream().mapToDouble(Double::doubleValue).toArray()));
        positions.clear();
        volts.clear();
    }

    private Action fit() {
        for (int i = 0; i < kFitStepsPerLoop; i++) {
            if (fit.step()) {
                MotionFit.Result result = fit.result();
                if (result.rmsError() * 360.0 > kMaxFitErrorDeg) {
                    return fail("measurement was not clean, try again");
                }
                measured = result;
                if (mode == Mode.MEASURE) {
                    status = "Done";
                    phase = Phase.IDLE;
                } else {
                    enter(Phase.MOVE);
                }
                break;
            }
        }
        return kStop;
    }

    // ── Set moves ───────────────────────────────────────────────────────────

    private Action move(double position) {
        double goal = kGoalsDeg[move];
        if (score == null) {
            phaseTime = 0.0;
            movePlanSeconds =
                    MoveScore.planSeconds(goal - position, moveVelocityDeg, moveAccelerationDeg);
            moveStartError = Math.abs(goal - position);
            lastProgressPosition = position;
            lastProgressTime = 0.0;
            score = new MoveScore(position, goal, movePlanSeconds, movePlanSeconds + kSettleWatchSeconds);
            status =
                    move == 0
                            ? "Set moves: going to the start"
                            : String.format("Set move %d of %d: to %.0f°", move, kGoalsDeg.length - 1, goal);
        }
        // The controller itself has no time limit on a blocked turret, so this test has one.
        double error = Math.abs(goal - position);
        if (error > moveStartError + kFarFromGoalDeg) {
            return fail("turret moved the wrong way");
        }
        if (Math.abs(position - lastProgressPosition) > 0.5) {
            lastProgressPosition = position;
            lastProgressTime = phaseTime;
        }
        if (error > kFarFromGoalDeg && phaseTime - lastProgressTime > kStuckSeconds) {
            return fail("turret stopped partway");
        }
        score.add(phaseTime, position);
        if (phaseTime >= movePlanSeconds + kSettleWatchSeconds) {
            if (move > 0) {
                worst = worst == null ? score.score() : worst.worst(score.score());
            }
            score = null;
            move++;
            if (move >= kGoalsDeg.length) {
                lastScore = worst;
                status = "Done";
                phase = Phase.IDLE;
                return kStop;
            }
        }
        return new Action(Kind.GOAL, goal);
    }

    // ── Results ─────────────────────────────────────────────────────────────

    public boolean isRunning() {
        return phase != Phase.IDLE;
    }

    /** True when the test stopped itself because something was wrong. */
    public boolean hasFailed() {
        return failed;
    }

    /** One line for the dashboard. */
    public String status() {
        return status;
    }

    /** Measured gains, once measuring has finished. */
    public Optional<MotionFit.Result> measured() {
        return Optional.ofNullable(measured);
    }

    /** The worst of the four set moves, once they have finished. */
    public Optional<MoveScore.Score> moves() {
        return Optional.ofNullable(lastScore);
    }
}
