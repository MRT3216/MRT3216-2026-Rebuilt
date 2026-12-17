package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.util.RumbleFeedback.Priority;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class RumbleFeedbackTest {
    private double now;
    private double out;
    private RumbleFeedback rumble;

    @BeforeEach
    void setUp() {
        now = 0.0;
        out = 0.0;
        rumble = new RumbleFeedback(v -> out = v, () -> now);
    }

    @Test
    void doubleBuzzPlaysOnOffOnThenStops() {
        rumble.request(Priority.AIMING, 0.15, 0.1, 0.15);
        assertEquals(1.0, out);
        now = 0.2;
        rumble.update();
        assertEquals(0.0, out);
        now = 0.3;
        rumble.update();
        assertEquals(1.0, out);
        now = 0.5;
        rumble.update();
        assertEquals(0.0, out);
        assertFalse(rumble.isPlaying());
    }

    @Test
    void lowerPriorityCannotCutOffHigher() {
        rumble.request(Priority.WARNING, 0.8);
        now = 0.1;
        rumble.request(Priority.TAG_SEEN, 0.2);
        now = 0.5;
        rumble.update();
        assertEquals(1.0, out); // still the warning
        now = 1.0; // warning (0.8 s) is over; the rejected cue must not play afterwards
        rumble.update();
        assertEquals(0.0, out);
        assertFalse(rumble.isPlaying());
    }

    @Test
    void enabledTicksAdvanceTheCueAndTurnItOff() {
        rumble.request(Priority.AIMING, 0.2, 0.1, 0.2);
        now = 0.1;
        rumble.tick(false);
        assertEquals(1.0, out);
        now = 0.25;
        rumble.tick(false);
        assertEquals(0.0, out);
        now = 0.4;
        rumble.tick(false);
        assertEquals(1.0, out);
        now = 0.6;
        rumble.tick(false);
        assertEquals(0.0, out);
        assertFalse(rumble.isPlaying());
    }

    @Test
    void higherPriorityReplacesLower() {
        rumble.request(Priority.TAG_SEEN, 0.2);
        now = 0.05;
        rumble.request(Priority.WARNING, 0.8);
        now = 0.5;
        rumble.update();
        assertEquals(1.0, out);
        assertTrue(rumble.isPlaying());
    }

    @Test
    void finishedPatternDoesNotBlockLowerPriority() {
        rumble.request(Priority.WARNING, 0.2);
        now = 1.0;
        rumble.request(Priority.TAG_SEEN, 0.2);
        assertEquals(1.0, out);
        now = 1.1; // the new cue is still inside its own 0.2 s
        rumble.update();
        assertEquals(1.0, out);
        now = 1.3;
        rumble.update();
        assertEquals(0.0, out);
    }

    @Test
    void cancelTurnsRumbleOff() {
        rumble.request(Priority.WARNING, 0.8);
        rumble.cancel();
        assertEquals(0.0, out);
        assertFalse(rumble.isPlaying());
    }

    @Test
    void shortCueAfterWarningRunsOnItsOwnScheduleOnlyOnceWarningEnds() {
        rumble.request(Priority.WARNING, 0.2);
        now = 0.3; // warning over
        rumble.request(Priority.TAG_SEEN, 0.2);
        assertEquals(1.0, out);
        now = 0.4; // after the warning's deadline, before the new cue's
        rumble.update();
        assertEquals(1.0, out);
        now = 0.55; // past the new cue's 0.2 s deadline
        rumble.update();
        assertEquals(0.0, out);
        assertFalse(rumble.isPlaying());
    }

    @Test
    void middlePriorityBeatsLowAndLosesToHigh() {
        rumble.request(Priority.AIMING, 0.5);
        now = 0.1;
        rumble.request(Priority.TAG_SEEN, 0.05); // ignored
        now = 0.2;
        rumble.update();
        assertEquals(1.0, out); // aiming still playing past the tag cue's end
        rumble.request(Priority.WARNING, 0.1, 0.1, 0.5); // replaces aiming
        now = 0.35;
        rumble.update();
        assertEquals(0.0, out); // warning's off segment, not aiming's
        rumble.request(Priority.AIMING, 0.5); // ignored while warning plays
        assertEquals(0.0, out); // aiming did not take over the off segment
        now = 0.45;
        rumble.update();
        assertEquals(1.0, out); // warning's second on segment
    }

    @Test
    void equalPriorityRequestRestartsTheTiming() {
        rumble.request(Priority.AIMING, 0.2);
        now = 0.15;
        rumble.request(Priority.AIMING, 0.2);
        now = 0.3; // past the first cue's end, inside the second
        rumble.update();
        assertEquals(1.0, out);
        now = 0.4;
        rumble.update();
        assertEquals(0.0, out);
    }

    @Test
    void disableDuringACueTurnsOutputOffAndStaysCleared() {
        rumble.request(Priority.WARNING, 0.8);
        assertEquals(1.0, out);
        rumble.tick(true);
        assertEquals(0.0, out);
        assertFalse(rumble.isPlaying());
        now = 0.1;
        rumble.tick(false); // re-enabled: the old cue does not come back
        assertEquals(0.0, out);
        assertFalse(rumble.isPlaying());
    }
}
