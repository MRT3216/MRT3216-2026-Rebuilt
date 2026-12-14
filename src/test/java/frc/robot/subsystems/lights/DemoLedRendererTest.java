package frc.robot.subsystems.lights;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.wpilibj.util.Color;
import org.junit.jupiter.api.Test;

class DemoLedRendererTest {
    private static final int N = 60;

    private static boolean anyLit(LedFrame f) {
        for (int i = 0; i < f.length; i++) {
            if (f.red(i) + f.green(i) + f.blue(i) > 0) return true;
        }
        return false;
    }

    @Test
    void gammaMapsEndpointsAndDarkensMidtones() {
        assertEquals(0, LedFrame.toByte(0.0));
        assertEquals(255, LedFrame.toByte(1.0));
        assertEquals(55, LedFrame.toByte(0.5)); // 0.5^2.2 * 255
        assertEquals(255, LedFrame.toByte(7.0));
        assertEquals(0, LedFrame.toByte(-1.0));
    }

    @Test
    void everyPatternLightsTheStripAndStaysInRangeAtManyTimes() {
        for (DemoLedPattern p : DemoLedPattern.values()) {
            for (double t = 0; t < 5; t += 0.137) {
                LedFrame f = new LedFrame(N);
                DemoLedRenderer.renderDemo(f, p, 1, t);
                assertTrue(anyLit(f), p + " at " + t);
                for (int i = 0; i < N; i++) {
                    assertTrue(f.red(i) >= 0 && f.red(i) <= 1);
                    assertTrue(f.green(i) >= 0 && f.green(i) <= 1);
                    assertTrue(f.blue(i) >= 0 && f.blue(i) <= 1);
                }
            }
        }
    }

    @Test
    void worksOnShortAndOddLengthStrips() {
        for (int n : new int[] {1, 7, 55, 144}) {
            for (DemoLedPattern p : DemoLedPattern.values()) {
                DemoLedRenderer.renderDemo(new LedFrame(n), p, 2, 3.3);
            }
            DemoLedRenderer.renderAttract(new LedFrame(n), null, 18.5);
            DemoLedRenderer.renderAuto(new LedFrame(n), 1.0);
            DemoLedRenderer.renderDefence(new LedFrame(n), 1.0);
        }
    }

    @Test
    void speedBarShowsOneTwoOrThreeBlocksAtTheEnd() {
        for (int level = 0; level < 3; level++) {
            LedFrame f = new LedFrame(N);
            f.fill(new Color(0.0, 0.0, 0.0), 0);
            LedEffects.speedBar(f, level, 2, new Color(1.0, 1.0, 1.0));
            int full = 0;
            for (int i = 0; i < N; i++) {
                if (f.red(i) > 0.9) full++;
            }
            assertEquals((level + 1) * 2, full);
            assertTrue(f.red(N - 1) > 0.9, "slowest block is always lit");
            assertEquals(0.0, f.red(0), 1e-9, "start of strip untouched");
        }
    }

    @Test
    void sparkleIsDeterministicForAGivenTime() {
        LedFrame a = new LedFrame(N);
        LedFrame b = new LedFrame(N);
        LedEffects.sparkle(a, new Color(0.0, 0.0, 0.0), 0, new Color(1.0, 1.0, 1.0), 4.2, 6.0);
        LedEffects.sparkle(b, new Color(0.0, 0.0, 0.0), 0, new Color(1.0, 1.0, 1.0), 4.2, 6.0);
        for (int i = 0; i < N; i++) {
            assertEquals(a.red(i), b.red(i), 0.0);
        }
        assertTrue(anyLit(a));
    }

    @Test
    void attractModeSwitchesToRainbowNearTheEndOfEachCycle() {
        LedFrame f = new LedFrame(N);
        DemoLedRenderer.renderAttract(f, null, 18.0); // inside the rainbow window (16..20)
        // A rainbow has pixels that are mostly red and pixels that are mostly not.
        double minRed = 1;
        double maxRed = 0;
        for (int i = 0; i < N; i++) {
            minRed = Math.min(minRed, f.red(i));
            maxRed = Math.max(maxRed, f.red(i));
        }
        assertTrue(maxRed - minRed > 0.5);
    }

    @Test
    void cometHeadMovesAlongTheStrip() {
        LedFrame early = new LedFrame(N);
        LedFrame late = new LedFrame(N);
        LedEffects.comet(early, new Color(1.0, 1.0, 1.0), new Color(1.0, 0.6, 0.0), 0.05, 0.5, 15);
        LedEffects.comet(late, new Color(1.0, 1.0, 1.0), new Color(1.0, 0.6, 0.0), 0.30, 0.5, 15);
        assertTrue(brightestIndex(late) > brightestIndex(early));
    }

    private static int brightestIndex(LedFrame f) {
        int best = 0;
        for (int i = 1; i < f.length; i++) {
            if (f.red(i) + f.green(i) + f.blue(i) > f.red(best) + f.green(best) + f.blue(best)) {
                best = i;
            }
        }
        return best;
    }
}
