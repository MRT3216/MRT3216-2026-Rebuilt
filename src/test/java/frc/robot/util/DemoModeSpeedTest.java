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
    void batteryScaleIsFullAboveThresholdAndFallsToTheFloor() {
        assertEquals(1.0, DemoMode.batteryScale(12.5));
        assertEquals(1.0, DemoMode.batteryScale(DemoMode.kFullSpeedVolts));
        assertEquals(DemoMode.kMinBatteryScale, DemoMode.batteryScale(DemoMode.kMinSpeedVolts), 1e-9);
        assertEquals(DemoMode.kMinBatteryScale, DemoMode.batteryScale(7.0), 1e-9);
        double mid = DemoMode.batteryScale((DemoMode.kFullSpeedVolts + DemoMode.kMinSpeedVolts) / 2);
        assertTrue(mid > DemoMode.kMinBatteryScale && mid < 1.0);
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
    void onDisableResetsSpeedModeToNormal() {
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
        assertEquals(0.0, DemoMode.capTurnRate(Double.POSITIVE_INFINITY, 5.0, false, 1.0));
        assertEquals(0.0, DemoMode.capTurnRate(2.0, 5.0, true, Double.NaN));
    }
}
