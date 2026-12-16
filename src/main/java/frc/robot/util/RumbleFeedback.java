package frc.robot.util;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/**
 * The one owner of the driver controller's rumble. Cues are patterns of alternating on/off segments
 * with a priority: a request is ignored while a higher-priority pattern is still playing, and a
 * request of equal or higher priority replaces what is playing. This keeps a short "tag seen" buzz
 * from cutting off a warning, and two cues from fighting over the same motor.
 */
public class RumbleFeedback extends SubsystemBase {
    /** Higher number wins. */
    public enum Priority {
        TAG_SEEN(1),
        AIMING(2),
        WARNING(3);

        final int rank;

        Priority(int rank) {
            this.rank = rank;
        }
    }

    private final DoubleConsumer output;
    private final DoubleSupplier clock;

    private double[] segments = new double[0];
    private double startSeconds = 0.0;
    private Priority priority = null;

    public RumbleFeedback(DoubleConsumer output) {
        this(output, Timer::getFPGATimestamp);
    }

    /** Test constructor with an injectable clock. */
    RumbleFeedback(DoubleConsumer output, DoubleSupplier clock) {
        this.output = output;
        this.clock = clock;
    }

    /**
     * Play a pattern: {@code segments} alternate on, off, on, ... in seconds (so {@code 0.15, 0.1,
     * 0.15} is a double buzz). Ignored while a higher-priority pattern is playing.
     */
    public void request(Priority newPriority, double... newSegments) {
        update();
        if (priority != null && priority.rank > newPriority.rank) return;
        priority = newPriority;
        segments = newSegments.clone();
        startSeconds = clock.getAsDouble();
        update();
    }

    /** Stop any pattern and turn the motors off. */
    public void cancel() {
        priority = null;
        segments = new double[0];
        output.accept(0.0);
    }

    /** Advance the pattern to the current time and drive the output. */
    void update() {
        if (priority == null) return;
        double t = clock.getAsDouble() - startSeconds;
        double edge = 0.0;
        for (int i = 0; i < segments.length; i++) {
            edge += segments[i];
            if (t < edge) {
                output.accept(i % 2 == 0 ? 1.0 : 0.0);
                return;
            }
        }
        cancel();
    }

    /** True while a pattern is still playing. */
    boolean isPlaying() {
        return priority != null;
    }

    @Override
    public void periodic() {
        tick(DriverStation.isDisabled());
    }

    /** One loop: a disabled robot drops any cue; otherwise the pattern advances. */
    void tick(boolean disabled) {
        if (disabled) {
            if (priority != null) cancel();
            return;
        }
        update();
    }
}
