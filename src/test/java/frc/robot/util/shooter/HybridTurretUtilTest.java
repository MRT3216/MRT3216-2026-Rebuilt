package frc.robot.util.shooter;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

class HybridTurretUtilTest {
    private static final double kEps = 1e-9;

    @Test
    void noRotationLaunchVelocityIsChassisVelocity() {
        double[] v = HybridTurretUtil.launchVelocity(new ChassisSpeeds(1.5, -0.5, 0.0), 1.0, 0.3, 0.2);
        assertEquals(1.5, v[0], kEps);
        assertEquals(-0.5, v[1], kEps);
    }

    @Test
    void spinningAddsTangentialVelocityAtTurret() {
        // Turret 1 m ahead of center, robot facing +X, spinning CCW at 2 rad/s:
        // the turret moves +Y at 2 m/s.
        double[] v = HybridTurretUtil.launchVelocity(new ChassisSpeeds(0.0, 0.0, 2.0), 0.0, 1.0, 0.0);
        assertEquals(0.0, v[0], kEps);
        assertEquals(2.0, v[1], kEps);
    }

    @Test
    void offsetIsRotatedIntoFieldFrame() {
        // Same turret, robot facing +Y (90 deg): turret is at +Y, CCW spin moves it -X.
        double[] v =
                HybridTurretUtil.launchVelocity(new ChassisSpeeds(0.0, 0.0, 2.0), Math.PI / 2, 1.0, 0.0);
        assertEquals(-2.0, v[0], kEps);
        assertEquals(0.0, v[1], kEps);
    }

    @Test
    void anubisTurretOffsetUnderSpin() {
        // Anubis turret is about (-5.5 in, +5.5 in) from center. At heading 0 and 3 rad/s CCW:
        // v = omega x r = (-omega*ry, omega*rx).
        double rx = -0.1397;
        double ry = 0.1397;
        double[] v = HybridTurretUtil.launchVelocity(new ChassisSpeeds(1.0, 0.0, 3.0), 0.0, rx, ry);
        assertEquals(1.0 - 3.0 * ry, v[0], kEps);
        assertEquals(3.0 * rx, v[1], kEps);
    }
}
