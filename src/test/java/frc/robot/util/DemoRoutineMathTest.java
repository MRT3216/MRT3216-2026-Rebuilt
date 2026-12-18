package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.util.DemoRoutineMath.OrbitSweep;
import frc.robot.util.DemoRoutineMath.Velocity;
import org.junit.jupiter.api.Test;

class DemoRoutineMathTest {
    private static final double EPS = 1e-9;

    @Test
    void wrapStaysInHalfOpenRange() {
        assertEquals(Math.PI, DemoRoutineMath.wrap(Math.PI), EPS);
        assertEquals(Math.PI, DemoRoutineMath.wrap(-Math.PI), EPS);
        assertEquals(0.5, DemoRoutineMath.wrap(0.5 + 4 * Math.PI), EPS);
        assertTrue(Double.isNaN(DemoRoutineMath.wrap(Double.NaN)));
        assertTrue(Double.isNaN(DemoRoutineMath.wrap(Double.POSITIVE_INFINITY)));
    }

    @Test
    void faceTargetErrorTurnsTheShortWay() {
        // Target straight ahead: no error.
        assertEquals(0.0, DemoRoutineMath.faceTargetError(0.0, 0, 0, 2, 0), EPS);
        // Target to the left: turn counter-clockwise (positive).
        assertEquals(Math.PI / 2, DemoRoutineMath.faceTargetError(0.0, 0, 0, 0, 2), EPS);
        // Facing +170 deg, target at -170 deg: 20 deg counter-clockwise, not 340 clockwise.
        double err =
                DemoRoutineMath.faceTargetError(
                        Math.toRadians(170), 0, 0, Math.cos(Math.toRadians(-170)), Math.sin(Math.toRadians(-170)));
        assertEquals(Math.toRadians(20), err, 1e-6);
    }

    @Test
    void turnTowardIsClampedAndSafeOnNaN() {
        assertEquals(1.0, DemoRoutineMath.turnToward(10.0, 3.0, 1.0), EPS);
        assertEquals(-1.0, DemoRoutineMath.turnToward(-10.0, 3.0, 1.0), EPS);
        assertEquals(0.3, DemoRoutineMath.turnToward(0.1, 3.0, 1.0), EPS);
        assertEquals(0.0, DemoRoutineMath.turnToward(Double.NaN, 3.0, 1.0), EPS);
    }

    @Test
    void seekSpinsUntilTagIsSeen() {
        assertEquals(0.6, DemoRoutineMath.seekOmega(false, 0.6), EPS);
        assertEquals(0.0, DemoRoutineMath.seekOmega(true, 0.6), EPS);
    }

    @Test
    void orbitOnTheCircleMovesPurelyTangentially() {
        // Robot 2 m east of the target, on the 2 m circle, counter-clockwise: moves north.
        Velocity v = DemoRoutineMath.orbitVelocity(2, 0, 0, 0, 2.0, 0.5, 1, 1.0, 0.3);
        assertEquals(0.0, v.vx(), EPS);
        assertEquals(0.5, v.vy(), EPS);
        // Clockwise: moves south.
        Velocity cw = DemoRoutineMath.orbitVelocity(2, 0, 0, 0, 2.0, 0.5, -1, 1.0, 0.3);
        assertEquals(-0.5, cw.vy(), EPS);
    }

    @Test
    void orbitPullsBackOntoTheCircleWithCappedCorrection() {
        // Robot 3 m out on a 2 m circle: radial correction inward, capped at 0.3 m/s.
        Velocity v = DemoRoutineMath.orbitVelocity(3, 0, 0, 0, 2.0, 0.5, 1, 1.0, 0.3);
        assertEquals(-0.3, v.vx(), EPS);
        assertEquals(0.5, v.vy(), EPS);
        // Too close: pushes outward.
        Velocity in = DemoRoutineMath.orbitVelocity(1.9, 0, 0, 0, 2.0, 0.5, 1, 1.0, 0.3);
        assertEquals(0.1, in.vx(), 1e-9);
    }

    @Test
    void orbitOnTopOfTargetStops() {
        assertEquals(Velocity.ZERO, DemoRoutineMath.orbitVelocity(0, 0, 0, 0, 2.0, 0.5, 1, 1.0, 0.3));
        assertEquals(
                Velocity.ZERO, DemoRoutineMath.orbitVelocity(Double.NaN, 0, 0, 0, 2.0, 0.5, 1, 1.0, 0.3));
    }

    @Test
    void orbitSweepReversesAtEachEnd() {
        double sweep = Math.toRadians(45);
        OrbitSweep s = new OrbitSweep(0.0, sweep, 1);
        assertEquals(1, s.update(Math.toRadians(10)));
        assertEquals(-1, s.update(Math.toRadians(46)));
        // Still past the end on the next loop: keeps heading back, never flips outward again.
        assertEquals(-1, s.update(Math.toRadians(47)));
        assertEquals(-1, s.update(Math.toRadians(0)));
        assertEquals(1, s.update(Math.toRadians(-45)));
        assertEquals(1, s.update(Math.toRadians(-50)));
    }

    @Test
    void orbitSweepWorksAcrossTheAngleSeam() {
        // Start bearing at 170 deg: +45 lands at -145 deg after wrapping.
        OrbitSweep s = new OrbitSweep(Math.toRadians(170), Math.toRadians(45), 1);
        assertEquals(1, s.update(Math.toRadians(-170)));
        assertEquals(-1, s.update(Math.toRadians(-144)));
    }

    @Test
    void radialVelocityMovesAlongTheLineToTheTarget() {
        // Robot 1.5 m east, station at 2.25 m: moves east (away), capped.
        Velocity away = DemoRoutineMath.radialVelocity(1.5, 0, 0, 0, 2.25, 2.0, 0.6);
        assertEquals(0.6, away.vx(), EPS);
        assertEquals(0.0, away.vy(), EPS);
        // Robot 3 m north, station at 2.5 m: moves south (closer), proportional.
        Velocity closer = DemoRoutineMath.radialVelocity(0, 3, 0, 0, 2.5, 1.0, 0.6);
        assertEquals(-0.5, closer.vy(), EPS);
        assertTrue(DemoRoutineMath.atDistance(0, 2.45, 0, 0, 2.5, 0.1));
        assertFalse(DemoRoutineMath.atDistance(0, 2.3, 0, 0, 2.5, 0.1));
    }

    @Test
    void leashCatchesDriftAndGarbage() {
        assertTrue(DemoRoutineMath.withinLeash(1, 1, 0, 0, 2.0));
        assertFalse(DemoRoutineMath.withinLeash(2, 2, 0, 0, 2.0));
        assertFalse(DemoRoutineMath.withinLeash(Double.NaN, 0, 0, 0, 2.0));
    }

    @Test
    void cappedLimitsSpeedKeepsDirectionAndStopsOnGarbage() {
        Velocity v = DemoRoutineMath.capped(new Velocity(3, 4, 5), 1.0, 2.0);
        assertEquals(0.6, v.vx(), EPS);
        assertEquals(0.8, v.vy(), EPS);
        assertEquals(2.0, v.omega(), EPS);
        Velocity slow = DemoRoutineMath.capped(new Velocity(0.1, 0, -0.1), 1.0, 2.0);
        assertEquals(0.1, slow.vx(), EPS);
        assertEquals(-0.1, slow.omega(), EPS);
        assertEquals(Velocity.ZERO, DemoRoutineMath.capped(new Velocity(Double.NaN, 0, 0), 1, 1));
        assertEquals(Velocity.ZERO, DemoRoutineMath.capped(null, 1, 1));
        // A zero or negative cap means stop, never an unbounded speed.
        Velocity z = DemoRoutineMath.capped(new Velocity(1, 0, 1), 0.0, -1.0);
        assertEquals(0.0, z.vx(), EPS);
        assertEquals(0.0, z.omega(), EPS);
    }

    @Test
    void pirouetteSwaysAroundFacingTheTarget() {
        double amp = Math.toRadians(60);
        assertEquals(0.0, DemoRoutineMath.pirouetteHeading(0.0, amp, 4.0, 0.0), EPS);
        assertEquals(amp, DemoRoutineMath.pirouetteHeading(0.0, amp, 4.0, 1.0), EPS);
        assertEquals(-amp, DemoRoutineMath.pirouetteHeading(0.0, amp, 4.0, 3.0), EPS);
        // Never more than the amplitude away from facing the target, so the turret stays in reach.
        for (double t = 0; t < 8; t += 0.05) {
            double h = DemoRoutineMath.pirouetteHeading(1.0, amp, 4.0, t);
            assertTrue(Math.abs(DemoRoutineMath.wrap(h - 1.0)) <= amp + EPS);
        }
        // A bad period holds facing the target.
        assertEquals(1.0, DemoRoutineMath.pirouetteHeading(1.0, amp, 0.0, 1.0), EPS);
    }
}
