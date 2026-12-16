package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.util.DemoMode.SpeedMode;
import org.junit.jupiter.api.Test;

class DemoModeSpeedTest {
    @Test
    void modeSpeedsAreThirtyFiftyEighty() {
        assertEquals(0.3, SpeedMode.SLOW.scalar);
        assertEquals(0.5, SpeedMode.NORMAL.scalar);
        assertEquals(0.8, SpeedMode.FAST.scalar);
    }

    @Test
    void withoutAllowFastTheCycleTogglesSlowAndNormalOnly() {
        assertEquals(SpeedMode.NORMAL, DemoMode.nextSpeedMode(SpeedMode.SLOW, false));
        assertEquals(SpeedMode.SLOW, DemoMode.nextSpeedMode(SpeedMode.NORMAL, false));
    }

    @Test
    void withAllowFastTheCycleVisitsAllThree() {
        assertEquals(SpeedMode.NORMAL, DemoMode.nextSpeedMode(SpeedMode.SLOW, true));
        assertEquals(SpeedMode.FAST, DemoMode.nextSpeedMode(SpeedMode.NORMAL, true));
        assertEquals(SpeedMode.SLOW, DemoMode.nextSpeedMode(SpeedMode.FAST, true));
    }

    @Test
    void fastNeverReachedFromSlowByOnePress() {
        // The dangerous case: pressing X to slow down must not jump to FAST.
        assertTrue(DemoMode.nextSpeedMode(SpeedMode.SLOW, true) != SpeedMode.FAST);
    }

    @Test
    void batteryScaleHasFixedThresholdsAndALinearFall() {
        assertEquals(1.0, DemoMode.batteryScale(12.5), 1e-9);
        assertEquals(1.0, DemoMode.batteryScale(10.5), 1e-9);
        assertEquals(0.8, DemoMode.batteryScale(9.75), 1e-9);
        assertEquals(0.6, DemoMode.batteryScale(9.0), 1e-9);
        assertEquals(0.6, DemoMode.batteryScale(7.0), 1e-9);
    }

    @Test
    void unknownBatteryReadingDoesNotSlowTheRobot() {
        assertEquals(1.0, DemoMode.batteryScale(0.0));
        assertEquals(1.0, DemoMode.batteryScale(-1.0));
    }

    @Test
    void speedUpIsLimitedPerLoop() {
        var out = DemoMode.limitSpeedUp(Translation2d.kZero, new Translation2d(0.5, 0.0), 0.06);
        assertEquals(0.06, out.getNorm(), 1e-9);
        assertEquals(0.0, out.getY(), 1e-9);
    }

    @Test
    void smallSpeedUpPassesThrough() {
        var target = new Translation2d(0.03, 0.0);
        assertEquals(target, DemoMode.limitSpeedUp(Translation2d.kZero, target, 0.06));
    }

    @Test
    void slowingDownIsNeverLimited() {
        var previous = new Translation2d(0.5, 0.0);
        var target = Translation2d.kZero;
        assertEquals(target, DemoMode.limitSpeedUp(previous, target, 0.06));
    }

    @Test
    void onDisableResetsASelectedModeToNormal() {
        DemoMode.onDisable();
        DemoMode.cycleSpeedMode(); // NORMAL -> SLOW (FAST is not allowed by default)
        assertEquals(SpeedMode.SLOW, DemoMode.speedMode());
        DemoMode.onDisable();
        assertEquals(SpeedMode.NORMAL, DemoMode.speedMode());
    }

    @Test
    void nonFiniteBatteryReadingFallsBackToTheWorstCaseScale() {
        assertEquals(DemoMode.kMinBatteryScale, DemoMode.batteryScale(Double.NaN));
        assertEquals(DemoMode.kMinBatteryScale, DemoMode.batteryScale(Double.POSITIVE_INFINITY));
        assertEquals(DemoMode.kMinBatteryScale, DemoMode.batteryScale(Double.NEGATIVE_INFINITY));
    }

    @Test
    void turnCapClampsInDemoModeOnly() {
        assertEquals(1.5, DemoMode.capTurnRate(4.0, 5.0, true, 0.3), 1e-9);
        assertEquals(-1.5, DemoMode.capTurnRate(-4.0, 5.0, true, 0.3), 1e-9);
        assertEquals(1.0, DemoMode.capTurnRate(1.0, 5.0, true, 0.3), 1e-9);
        // Demo mode off: never changed, even beyond the maximum.
        assertEquals(9.0, DemoMode.capTurnRate(9.0, 5.0, false, 0.3), 1e-9);
    }

    @Test
    void nonFiniteTurnRequestOrScalarStaysFinite() {
        assertEquals(0.0, DemoMode.capTurnRate(Double.NaN, 5.0, true, 0.3));
        assertEquals(0.0, DemoMode.capTurnRate(Double.POSITIVE_INFINITY, 5.0, true, 1.0));
        // demo off: untouched
        assertEquals(4.0, DemoMode.capTurnRate(4.0, 5.0, false, 0.3));
        assertEquals(0.0, DemoMode.capTurnRate(2.0, 5.0, true, Double.NaN));
    }

    // --- The drive path: shapeDrive is what DriveCommands calls every loop. ---

    private static final double kMaxAngular = 5.0;
    private static final double kDt = 0.02;

    @Test
    void driveStepLimitsSpeedUpUsingTheModeRate() {
        var slow =
                DemoMode.shapeDrive(
                        Translation2d.kZero,
                        new Translation2d(0.3, 0.0),
                        0.0,
                        kMaxAngular,
                        true,
                        SpeedMode.SLOW.accelPerSec * kDt,
                        SpeedMode.SLOW.scalar);
        assertEquals(SpeedMode.SLOW.accelPerSec * kDt, slow.linear().getNorm(), 1e-9);
        var normal =
                DemoMode.shapeDrive(
                        Translation2d.kZero,
                        new Translation2d(0.3, 0.0),
                        0.0,
                        kMaxAngular,
                        true,
                        SpeedMode.NORMAL.accelPerSec * kDt,
                        SpeedMode.NORMAL.scalar);
        assertTrue(normal.linear().getNorm() > slow.linear().getNorm());
    }

    @Test
    void driveStepCapsHeadingAssistedTurnRateToTheModeAndBattery() {
        // Heading assist asks for 4 rad/s on top of the driver: capped to the mode's fraction.
        double sag = DemoMode.scalarFor(SpeedMode.NORMAL, 9.0); // 0.5 * 0.6 = 0.3
        var out =
                DemoMode.shapeDrive(
                        Translation2d.kZero,
                        Translation2d.kZero,
                        4.0,
                        kMaxAngular,
                        true,
                        SpeedMode.NORMAL.accelPerSec * kDt,
                        sag);
        assertEquals(0.3 * kMaxAngular, out.omega(), 1e-9);
        // A healthy battery allows more.
        double healthy = DemoMode.scalarFor(SpeedMode.NORMAL, 12.0);
        var out2 =
                DemoMode.shapeDrive(
                        Translation2d.kZero,
                        Translation2d.kZero,
                        4.0,
                        kMaxAngular,
                        true,
                        SpeedMode.NORMAL.accelPerSec * kDt,
                        healthy);
        assertEquals(0.5 * kMaxAngular, out2.omega(), 1e-9);
    }

    @Test
    void driveStepIsUntouchedWithDemoModeOff() {
        var target = new Translation2d(0.9, 0.0);
        var out = DemoMode.shapeDrive(Translation2d.kZero, target, 9.0, kMaxAngular, false, 0.001, 0.3);
        assertEquals(target, out.linear());
        assertEquals(9.0, out.omega(), 1e-9);
    }

    @Test
    void driveStepNeverSlowsAStopRequest() {
        var out =
                DemoMode.shapeDrive(
                        new Translation2d(0.5, 0.0),
                        Translation2d.kZero,
                        0.0,
                        kMaxAngular,
                        true,
                        SpeedMode.SLOW.accelPerSec * kDt,
                        SpeedMode.SLOW.scalar);
        assertEquals(Translation2d.kZero, out.linear());
    }

    @Test
    void driveStepKeepsNonFiniteRequestsFinite() {
        var out =
                DemoMode.shapeDrive(
                        Translation2d.kZero,
                        new Translation2d(Double.NaN, 0.2),
                        Double.NaN,
                        kMaxAngular,
                        true,
                        0.06,
                        0.5);
        assertTrue(Double.isFinite(out.linear().getX()) && Double.isFinite(out.linear().getY()));
        assertTrue(Double.isFinite(out.omega()));
    }

    @Test
    void closingTheGateRevokesFastAndReopeningDoesNotRestoreIt() {
        SpeedMode stored = DemoMode.revokeFast(SpeedMode.FAST, false);
        assertEquals(SpeedMode.NORMAL, stored);
        assertEquals(SpeedMode.NORMAL, DemoMode.revokeFast(stored, true));
        assertEquals(SpeedMode.FAST, DemoMode.revokeFast(SpeedMode.FAST, true));
        assertEquals(SpeedMode.SLOW, DemoMode.revokeFast(SpeedMode.SLOW, false));
    }

    @Test
    void reversalBrakesAtOnceAndOnlyTheNewDirectionIsLimited() {
        Translation2d out =
                DemoMode.limitSpeedUp(new Translation2d(0.29, 0.0), new Translation2d(-0.30, 0.0), 0.04);
        assertEquals(-0.04, out.getX(), 1e-9);
        assertEquals(0.0, out.getY(), 1e-9);
        // A smaller reverse request is still not faster than the limit allows.
        Translation2d small =
                DemoMode.limitSpeedUp(new Translation2d(0.29, 0.0), new Translation2d(-0.02, 0.0), 0.04);
        assertEquals(-0.02, small.getX(), 1e-9);
    }

    @Test
    void equalSpeedReversalIsLimited() {
        Translation2d out =
                DemoMode.limitSpeedUp(new Translation2d(0.30, 0.0), new Translation2d(-0.30, 0.0), 0.04);
        assertEquals(-0.04, out.getX(), 1e-9);
    }

    @Test
    void periodicRevokesFastWhileTheGateIsClosedEvenIfNobodyReadsTheMode() {
        try {
            DemoMode.setFastGateForTest(true);
            DemoMode.setStoredSpeedModeForTest(SpeedMode.FAST);
            DemoMode.setFastGateForTest(false);
            DemoMode.periodic(); // nothing else reads the mode while the gate is closed
            DemoMode.setFastGateForTest(true);
            assertEquals(SpeedMode.NORMAL, DemoMode.speedMode());
        } finally {
            DemoMode.setFastGateForTest(null);
            DemoMode.onDisable();
        }
    }

    @Test
    void sidewaysTurnStartsFromStandstillAlongTheNewDirection() {
        Translation2d out =
                DemoMode.limitSpeedUp(new Translation2d(0.30, 0.0), new Translation2d(0.0, 0.30), 0.04);
        assertEquals(0.0, out.getX(), 1e-9);
        assertEquals(0.04, out.getY(), 1e-9);
    }

    @Test
    void limiterIsContinuousAcrossThePerpendicularBoundary() {
        Translation2d before =
                DemoMode.limitSpeedUp(
                        new Translation2d(0.30, 0.0), new Translation2d(0.001, 0.30), 0.04);
        Translation2d after =
                DemoMode.limitSpeedUp(
                        new Translation2d(0.30, 0.0), new Translation2d(-0.001, 0.30), 0.04);
        assertTrue(before.minus(after).getNorm() < 0.01);
    }

    @Test
    void partlyForwardTurnKeepsTheAlongComponent() {
        // 45 degrees from the old direction: 0.30 * cos(45) along the new direction, plus the step.
        Translation2d target = new Translation2d(0.2, 0.2);
        Translation2d out = DemoMode.limitSpeedUp(new Translation2d(0.30, 0.0), target, 0.04);
        double along = 0.30 * Math.cos(Math.PI / 4);
        assertEquals(along + 0.04, out.getNorm(), 1e-9);
        assertEquals(Math.PI / 4, Math.atan2(out.getY(), out.getX()), 1e-9);
    }

    @Test
    void brakingAndStoppingStayImmediate() {
        assertEquals(
                new Translation2d(0.1, 0.0),
                DemoMode.limitSpeedUp(new Translation2d(0.5, 0.0), new Translation2d(0.1, 0.0), 0.04));
        assertEquals(
                Translation2d.kZero,
                DemoMode.limitSpeedUp(new Translation2d(0.5, 0.2), Translation2d.kZero, 0.04));
    }

    @Test
    void demoOffPassesRequestsThroughUntouched() {
        var out =
                DemoMode.shapeDrive(
                        Translation2d.kZero, new Translation2d(0.9, 0.0), 3.0, kMaxAngular, false, 0.01, 0.3);
        assertEquals(0.9, out.linear().getX());
        assertEquals(3.0, out.omega());
    }

    @Test
    void nonFinitePreviousCommandFromDemoOffDoesNotPoisonTheNextLoop() {
        var out =
                DemoMode.shapeDrive(
                        new Translation2d(Double.NaN, Double.POSITIVE_INFINITY),
                        new Translation2d(0.3, 0.1),
                        1.0,
                        kMaxAngular,
                        true,
                        0.06,
                        0.5);
        assertTrue(Double.isFinite(out.linear().getX()) && Double.isFinite(out.linear().getY()));
        assertTrue(out.linear().getNorm() <= 0.06 + 1e-9);
    }
}
