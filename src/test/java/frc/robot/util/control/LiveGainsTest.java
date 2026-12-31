package frc.robot.util.control;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class LiveGainsTest {
    private double typedP = 60.0;
    private final LiveGains gains =
            new LiveGains("Turret", true)
                    .add("kP", () -> typedP, 60.0, 0.0, 150.0)
                    .add("kS", () -> 0.25, 0.25, 0.0, 1.5);

    @Test
    void reportsAChangeOnce() {
        assertFalse(gains.update(), "nothing typed yet");
        typedP = 45.0;
        assertTrue(gains.update());
        assertFalse(gains.update());
        assertEquals(45.0, gains.get("kP"));
        assertEquals("kP 45  kS 0.25", gains.inUse());
    }

    @Test
    void refusesBadValuesAndKeepsTheLastGoodOne() {
        typedP = 45.0;
        gains.update();
        for (double bad : new double[] {1800.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY}) {
            typedP = bad;
            assertFalse(gains.update());
            assertEquals(45.0, gains.get("kP"));
            assertEquals("kP must be 0 to 150. Still using 45", gains.message());
        }
        typedP = 45.0;
        assertFalse(gains.update());
        assertEquals("OK", gains.message());
    }

    @Test
    void refusesACodeValueOutsideItsOwnRange() {
        LiveGains bad = new LiveGains("Turret", true);
        assertThrows(
                IllegalArgumentException.class, () -> bad.add("kP", () -> 180.0, 180.0, 0.0, 150.0));
    }
}
