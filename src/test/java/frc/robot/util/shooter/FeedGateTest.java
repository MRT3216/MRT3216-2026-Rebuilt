package frc.robot.util.shooter;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class FeedGateTest {
    private static final FeedGate.Tolerances kTol = new FeedGate.Tolerances(2.0, 1.0, 30.0, 6.0, 3.0, 0.1);

    @Test
    void demoModeSkipsOnlyTheWindow() {
        assertTrue(FeedGate.allowed(true, false, true));
        assertFalse(FeedGate.allowed(true, false, false), "demo still needs a valid shot");
        assertFalse(FeedGate.allowed(true, true, false));
    }

    @Test
    void competitionHonorsTheWindow() {
        assertFalse(FeedGate.allowed(false, false, true));
        assertTrue(FeedGate.allowed(false, true, true));
        assertFalse(FeedGate.allowed(false, true, false));
    }

    @Test
    void eachMechanismBlocksOnItsOwn() {
        var gate = new FeedGate(kTol);
        assertTrue(gate.mechanismsReady(1.9, 0.9, 29.0));
        assertFalse(gate.mechanismsReady(2.1, 0.0, 0.0), "turret");
        assertFalse(gate.mechanismsReady(0.0, -1.1, 0.0), "hood");
        assertFalse(gate.mechanismsReady(0.0, 0.0, -31.0), "flywheel");
        assertFalse(gate.mechanismsReady(Double.NaN, 0.0, 0.0), "bad sample");
    }

    @Test
    void startNeedsReadinessHeldForTheHoldTime() {
        var gate = new FeedGate(kTol);
        assertFalse(gate.canStart(true, true, 10.00));
        assertFalse(gate.canStart(true, true, 10.05));
        assertTrue(gate.canStart(true, true, 10.10));
    }

    @Test
    void oneStaleLoopCannotStartABurst() {
        // A target change: the first loop still reads "ready" against old setpoints, the next
        // loop sees the new error. The hold restarts, so no ball leaves on the stale reading.
        var gate = new FeedGate(kTol);
        assertFalse(gate.canStart(true, true, 0.00));
        assertFalse(gate.canStart(true, false, 0.02));
        assertFalse(gate.canStart(true, true, 0.04));
        assertFalse(gate.canStart(true, true, 0.12));
        assertTrue(gate.canStart(true, true, 0.14));
    }

    @Test
    void notAllowedRestartsTheHold() {
        var gate = new FeedGate(kTol);
        gate.canStart(true, true, 0.0);
        assertFalse(gate.canStart(false, true, 0.2));
        assertFalse(gate.canStart(true, true, 0.25));
        assertTrue(gate.canStart(true, true, 0.35));
    }

    @Test
    void burstStopsWhenAimDriftsOrPermissionEnds() {
        var gate = new FeedGate(kTol);
        assertTrue(gate.canContinue(true, 5.0, 2.5), "tracking lag inside the continue band");
        assertFalse(gate.canContinue(true, 6.5, 0.0), "turret moved to a new target");
        assertFalse(gate.canContinue(true, 0.0, 3.5), "hood moved to a new target");
        assertFalse(gate.canContinue(false, 0.0, 0.0), "window closed or shot invalid");
    }

    @Test
    void newBurstMustEarnReadinessAgain() {
        var gate = new FeedGate(kTol);
        gate.canStart(true, true, 0.0);
        assertTrue(gate.canStart(true, true, 0.1));
        gate.reset();
        assertFalse(gate.canStart(true, true, 5.0), "no carry-over from the last burst");
        assertTrue(gate.canStart(true, true, 5.1));
    }

    @Test
    void rejectsContinueBandTighterThanStart() {
        assertThrows(
                IllegalArgumentException.class, () -> new FeedGate.Tolerances(2.0, 1.0, 30.0, 1.0, 3.0, 0.1));
    }
}
