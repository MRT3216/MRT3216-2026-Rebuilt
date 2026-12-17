package frc.robot.util.shooter;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kRobotToTurretTransform;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation3d;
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

    // --- Full solver regressions: production entry point, turret offset and HUB table ---

    private static final Translation3d kTarget = new Translation3d(8.0, 4.0, 2.0);
    private static final ShootingLookupTable kHub = new ShootingLookupTable(ShootingLookupTable.Mode.HUB);

    /**
     * The production path: every ShooterSystem command passes {@code drive.getChassisSpeeds()}
     * (robot-relative) straight into this method, which does the frame conversion itself.
     */
    private static HybridTurretUtil.ShotSolution moving(Pose2d pose, ChassisSpeeds robotRelative) {
        return HybridTurretUtil.computeMovingShotFromRobotSpeeds(
                pose, robotRelative, kTarget, 10, Meters.of(0.001), kHub);
    }

    private static HybridTurretUtil.ShotSolution still(Pose2d pose) {
        return HybridTurretUtil.computeStaticShot(pose, kTarget, kHub);
    }

    @Test
    void facingAwayDrivingForwardLeadsFarther() {
        // Robot faces 180 deg (away from the target) and drives forward, i.e. toward field -X,
        // away from the target. The ball inherits -X, so the solver must aim farther.
        // The old bug (robot-relative speeds) read this as driving toward the target.
        var pose = new Pose2d(4.0, 4.0, Rotation2d.fromDegrees(180));
        var shot = moving(pose, new ChassisSpeeds(1.0, 0.0, 0.0));
        assertTrue(shot.isValid());
        assertTrue(
                shot.leadDistance().in(Meters) > still(pose).leadDistance().in(Meters) + 0.5,
                "lead distance " + shot.leadDistance());
    }

    @Test
    void sidewaysHeadingStrafesTheLeadTheRightWay() {
        // Facing +Y (90 deg), robot-forward motion is field +Y. The ball drifts +Y, so the aim
        // point moves -Y: a smaller (more clockwise) azimuth than the still shot.
        var pose = new Pose2d(4.0, 4.0, Rotation2d.fromDegrees(90));
        var shot = moving(pose, new ChassisSpeeds(1.0, 0.0, 0.0));
        double deltaRad = shot.turretAzimuth().in(Radians) - still(pose).turretAzimuth().in(Radians);
        assertTrue(deltaRad < -0.1, "azimuth change " + deltaRad);
    }

    @Test
    void robotRelativeStrafeAtANonzeroHeadingLeadsAlongFieldVelocity() {
        // Heading 90 deg: robot-left (+vy) is field -X. A pure strafe must give the same shot as the
        // equivalent field velocity (-1, 0) passed straight to the field-frame solver, so dropping
        // the strafe component (vy) would fail this.
        // Placed so the hub is straight ahead (+Y) and the strafe (field -X) is across the line of
        // sight, where it moves the aim.
        var pose = new Pose2d(8.0, 0.0, Rotation2d.fromDegrees(90));
        var strafe = moving(pose, new ChassisSpeeds(0.0, 1.0, 0.0));
        var expected =
                HybridTurretUtil.computeMovingShot(
                        pose, new ChassisSpeeds(-1.0, 0.0, 0.0), kTarget, 10, Meters.of(0.001), kHub);
        assertEquals(
                expected.turretAzimuth().in(Radians), strafe.turretAzimuth().in(Radians), 1e-6);
        assertEquals(expected.leadDistance().in(Meters), strafe.leadDistance().in(Meters), 1e-6);
        assertTrue(
                Math.abs(strafe.turretAzimuth().in(Radians) - still(pose).turretAzimuth().in(Radians))
                        > 0.05,
                "strafe changes the aim");
    }

    @Test
    void spinningInPlaceLeadsForTheTurretOffset() {
        // No translation, 3 rad/s CCW at heading 0. With the production turret offset the turret
        // moves at omega x r; the lead must match a shot aimed with that velocity directly.
        var pose = new Pose2d(4.0, 4.0, Rotation2d.kZero);
        var spin = new ChassisSpeeds(0.0, 0.0, 3.0);
        var shot = moving(pose, spin);

        double ox = kRobotToTurretTransform.getTranslation().getX();
        double oy = kRobotToTurretTransform.getTranslation().getY();
        double[] v = HybridTurretUtil.launchVelocity(spin, 0.0, ox, oy);
        var asTranslation = new ChassisSpeeds(v[0], v[1], 0.0);
        var expected =
                HybridTurretUtil.computeMovingShot(pose, asTranslation, kTarget, 10, Meters.of(0.001), kHub);

        assertTrue(Math.hypot(v[0], v[1]) > 0.1, "production offset gives real turret speed");
        assertEquals(
                expected.turretAzimuth().in(Radians), shot.turretAzimuth().in(Radians), 1e-9);
        assertEquals(expected.leadDistance().in(Meters), shot.leadDistance().in(Meters), 1e-9);
        assertTrue(
                Math.abs(shot.turretAzimuth().in(Radians) - still(pose).turretAzimuth().in(Radians))
                        > 0.01,
                "spin changes the aim");
    }

    @Test
    void spinningAtANonzeroHeadingRotatesTheTurretOffset() {
        // Heading 90 deg, 3 rad/s CCW, no translation. Hand-computed independently of
        // launchVelocity: the turret offset rotated into the field frame, then v = omega x r.
        double heading = Math.toRadians(90);
        double omega = 3.0;
        var pose = new Pose2d(4.0, 4.0, new Rotation2d(heading));
        var shot = moving(pose, new ChassisSpeeds(0.0, 0.0, omega));

        double ox = kRobotToTurretTransform.getTranslation().getX();
        double oy = kRobotToTurretTransform.getTranslation().getY();
        double rx = ox * Math.cos(heading) - oy * Math.sin(heading);
        double ry = ox * Math.sin(heading) + oy * Math.cos(heading);
        var expected =
                HybridTurretUtil.computeMovingShot(
                        pose,
                        new ChassisSpeeds(-omega * ry, omega * rx, 0.0),
                        kTarget,
                        10,
                        Meters.of(0.001),
                        kHub);
        // What a solver that ignored the heading (unrotated offset) would give instead.
        var headingIgnored =
                HybridTurretUtil.computeMovingShot(
                        pose,
                        new ChassisSpeeds(-omega * oy, omega * ox, 0.0),
                        kTarget,
                        10,
                        Meters.of(0.001),
                        kHub);

        assertEquals(
                expected.turretAzimuth().in(Radians), shot.turretAzimuth().in(Radians), 1e-9);
        assertEquals(expected.leadDistance().in(Meters), shot.leadDistance().in(Meters), 1e-9);
        assertTrue(
                Math.abs(
                                headingIgnored.turretAzimuth().in(Radians)
                                        - shot.turretAzimuth().in(Radians))
                        > 1e-3,
                "the test can tell a rotated offset from an unrotated one");
    }
}
