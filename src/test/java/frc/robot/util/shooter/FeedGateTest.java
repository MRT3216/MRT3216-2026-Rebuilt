package frc.robot.util.shooter;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class FeedGateTest {
    private static final FeedGate.Tolerances kTol =
            new FeedGate.Tolerances(2.0, 1.0, 30.0, 6.0, 3.0, 0.1);
    private static final double kDt = 0.02;

    private FeedGate gate;
    private double now;

    // The mechanisms' current state and this loop's targets; tests change these between loops.
    private boolean demo;
    private boolean shift;
    private boolean valid;
    private double turret;
    private double turretAim;
    private double hood;
    private double hoodTarget;
    private double flywheel;
    private double flywheelTarget;

    @BeforeEach
    void settledOnTarget() {
        gate = new FeedGate(kTol);
        now = 10.0;
        demo = false;
        shift = true;
        valid = true;
        turret = 30.0;
        turretAim = 30.0;
        hood = 8.0;
        hoodTarget = 8.0;
        flywheel = 3000.0;
        flywheelTarget = 3000.0;
    }

    /** Runs one 20 ms loop and returns the feeder decision for that loop. */
    private boolean tick() {
        boolean feed =
                gate.update(
                        new FeedGate.Sample(
                                demo,
                                shift,
                                valid,
                                turret,
                                turretAim,
                                FeedGate.reachable(turretAim, -90.0, 155.0),
                                hood,
                                hoodTarget,
                                flywheel,
                                flywheelTarget,
                                now));
        now += kDt;
        return feed;
    }

    /** Ticks until the hold completes; returns the loop count, or -1 if it never feeds. */
    private int loopsToFeed(int max) {
        for (int i = 1; i <= max; i++) {
            if (tick()) return i;
        }
        return -1;
    }

    @Test
    void startsOnlyAfterTheHold() {
        // Hold 0.1 s = loops at t=0, .02, .04, .06, .08, .10 -> feeds on the 6th loop.
        assertEquals(6, loopsToFeed(20));
    }

    @Test
    void aStalledLoopRestartsTheHold() {
        // Ready on one loop, then a 100 ms stall: the stall must not count as held-ready time.
        assertFalse(tick());
        now += 0.1 - kDt; // next sample arrives 100 ms after the first
        assertFalse(tick(), "stall alone does not complete the hold");
        // From the stalled sample, a full continuous hold is needed again (5 more loops).
        assertEquals(5, loopsToFeed(20));
    }

    @Test
    void aStallDuringABurstEndsItUntilAFreshHold() {
        assertEquals(6, loopsToFeed(20));
        turret = 35.0; // 5 deg off: inside the 6 deg continue band, outside the 2 deg start band
        assertTrue(tick(), "a normal loop keeps the burst");
        now += 0.1 - kDt; // 100 ms stall
        assertFalse(tick(), "first sample after the stall does not feed");
        assertEquals(-1, loopsToFeed(20), "5 deg is not good enough to start again");
        turret = 30.0;
        assertEquals(6, loopsToFeed(20), "a fresh full hold is needed");
    }

    @Test
    void aGapJustInsideTheLimitKeepsTheHold() {
        assertFalse(tick());
        now += FeedGate.kMaxSampleGapSeconds - kDt; // 50 ms gap: still continuous
        assertFalse(tick());
        // Held since the first sample: 0.05 s done, 0.1 s reached after 3 more 20 ms loops.
        assertEquals(3, loopsToFeed(20));
    }

    @Test
    void eachMechanismBlocksTheStartOnItsOwn() {
        turret = 32.5;
        assertEquals(-1, loopsToFeed(20), "turret");
        settledOnTarget();
        hood = 6.8;
        assertEquals(-1, loopsToFeed(20), "hood");
        settledOnTarget();
        flywheel = 2960.0;
        assertEquals(-1, loopsToFeed(20), "flywheel");
        settledOnTarget();
        valid = false;
        assertEquals(-1, loopsToFeed(20), "invalid shot");
        settledOnTarget();
        turret = Double.NaN;
        assertEquals(-1, loopsToFeed(20), "bad sample");
    }

    @Test
    void targetChangeOnTheFinalHoldLoopDoesNotFeed() {
        // Mechanisms settled on the old targets for 5 loops; on the loop that would complete the
        // hold, the requested targets move. The gate sees the new targets that same loop.
        for (int i = 0; i < 5; i++) assertFalse(tick());
        turretAim = 50.0;
        hoodTarget = 11.0;
        flywheelTarget = 3400.0;
        assertFalse(tick(), "no ball on the old aim");
        // Mechanisms reach the new targets: the full hold must be earned again.
        turret = 50.0;
        hood = 11.0;
        flywheel = 3400.0;
        assertEquals(6, loopsToFeed(20));
    }

    @Test
    void turretParkedAtItsLimitIsNotAimed() {
        // The shot needs 170 deg but the turret's travel ends at 155; a clamped command would read
        // zero error. The gate compares against the needed direction, so it never feeds.
        turretAim = 170.0;
        turret = 155.0;
        assertEquals(-1, loopsToFeed(50));
    }

    @Test
    void aimJustPastTheTravelLimitNeverFeeds() {
        turretAim = 156.0; // 1 deg past the +155 stop; turret parked on the stop reads 1 deg error
        turret = 155.0;
        assertEquals(-1, loopsToFeed(50));
        settledOnTarget();
        turretAim = -91.0;
        turret = -90.0;
        assertEquals(-1, loopsToFeed(50), "same at the -90 stop");
    }

    @Test
    void aimLeavingTheWindowMidBurstStopsIt() {
        turretAim = 154.0;
        turret = 154.0;
        assertEquals(6, loopsToFeed(20));
        turretAim = 157.0; // turret at its stop would be 2 deg short: inside the continue band
        turret = 155.0;
        assertFalse(tick(), "unreachable aim ends the burst");
    }

    @Test
    void reachableHandlesWrap() {
        assertTrue(FeedGate.reachable(155.0, -90.0, 155.0));
        assertFalse(FeedGate.reachable(155.1, -90.0, 155.0));
        assertTrue(FeedGate.reachable(-250.0, -90.0, 155.0), "-250 is the same direction as +110");
        assertFalse(FeedGate.reachable(-200.0, -90.0, 155.0), "-200 is +160: past the stop");
        assertFalse(FeedGate.reachable(Double.NaN, -90.0, 155.0));
    }

    @Test
    void turretErrorWrapsAcross180() {
        assertEquals(-2.0, FeedGate.angleErrorDeg(178.0, -180.0), 1e-9);
        assertEquals(2.0, FeedGate.angleErrorDeg(-178.0, 180.0), 1e-9);
        assertEquals(0.0, FeedGate.angleErrorDeg(-90.0, 270.0), 1e-9);
        turret = 154.0;
        turretAim = -206.0; // the same direction as +154, written the other way round
        assertEquals(6, loopsToFeed(20), "same direction in another wrap counts as aimed");
    }

    @Test
    void stopsOnTheSameLoopPermissionIsLost() {
        assertEquals(6, loopsToFeed(20));
        assertTrue(tick());
        shift = false;
        assertFalse(tick(), "window closed: off this loop, not next");
    }

    @Test
    void stopsOnTheSameLoopTheShotTurnsInvalid() {
        assertEquals(6, loopsToFeed(20));
        valid = false;
        assertFalse(tick());
    }

    @Test
    void burstToleratesTrackingLagButStopsOnDrift() {
        assertEquals(6, loopsToFeed(20));
        turret = 35.0; // 5 deg lag: inside the continue band
        hood = 10.5; // 2.5 deg: inside
        flywheel = 2700.0; // a ball dips the flywheel: not checked mid-burst
        assertTrue(tick());
        turretAim = 40.0; // target moves on: turret 35 is now 5 deg behind, still inside
        assertTrue(tick());
        turret = 33.5; // 6.5 deg behind
        assertFalse(tick(), "turret left the continue band");
    }

    @Test
    void hoodAloneLeavingItsBandStopsTheBurst() {
        assertEquals(6, loopsToFeed(20));
        hood = 11.5; // 3.5 deg off; turret and permission steady
        assertFalse(tick(), "hood left the continue band");
        hood = 8.0;
        assertEquals(6, loopsToFeed(20), "full hold again");
    }

    @Test
    void newBurstMustEarnTheHoldAgain() {
        assertEquals(6, loopsToFeed(20));
        shift = false;
        assertFalse(tick());
        shift = true;
        assertEquals(6, loopsToFeed(20), "no carry-over from the last burst");
    }

    @Test
    void demoModeSkipsOnlyTheWindow() {
        demo = true;
        shift = false;
        assertEquals(6, loopsToFeed(20));
        settledOnTarget();
        demo = true;
        shift = false;
        valid = false;
        assertEquals(-1, loopsToFeed(20), "demo still needs a valid shot");
    }

    @Test
    void competitionHonorsTheWindow() {
        shift = false;
        assertEquals(-1, loopsToFeed(20));
    }

    @Test
    void resetEndsABurst() {
        assertEquals(6, loopsToFeed(20));
        gate.reset();
        assertFalse(gate.isFeeding());
        assertEquals(6, loopsToFeed(20));
    }

    @Test
    void rejectsContinueBandTighterThanStart() {
        assertThrows(
                IllegalArgumentException.class,
                () -> new FeedGate.Tolerances(2.0, 1.0, 30.0, 1.0, 3.0, 0.1));
    }
}
