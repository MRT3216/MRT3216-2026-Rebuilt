package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class IntakePivotArrivalTest {
    private static void check(boolean expected, boolean trusted, double armDeg, double goalDeg) {
        assertEquals(
                expected,
                IntakePivotSubsystem.hasArrived(trusted, armDeg / 360.0, goalDeg / 360.0),
                "arm " + armDeg + ", goal " + goalDeg);
    }

    @Test
    void deployIsDoneAtOrPastTheStop() {
        check(false, true, 3.2, 0);
        check(true, true, 2.8, 0);
        check(true, true, 0, 0);
        check(true, true, -4, 0);
        check(true, true, -10, 0);
    }

    @Test
    void otherMovesAreDoneWithinOneDegreeEitherWay() {
        check(false, true, 123.8, 125);
        check(true, true, 124.2, 125);
        check(true, true, 125.8, 125);
        check(false, true, 126.2, 125);
        check(false, true, 0, 125);
    }

    @Test
    void anUntrustedPositionNeverCounts() {
        check(false, false, 0, 0);
        check(false, false, 125, 125);
    }
}
