package frc.robot.util.shooter;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.shooter.ShooterConstants.ShootMode;
import org.junit.jupiter.api.Test;

/**
 * The shooting commands' real solution path. Every command takes a {@link RobotMotion} (the
 * bindings pass {@code drive}), so these tests feed a fake robot exactly what {@code Drive} reports:
 * a field pose and ROBOT-relative speeds.
 */
class ShotSolutionSupplierTest {
    private static final Translation3d kTarget = new Translation3d(8.0, 4.0, 2.0);
    private static final ShootingLookupTable kHub =
            new ShootingLookupTable(ShootingLookupTable.Mode.HUB);

    private static RobotMotion robot(Pose2d pose, ChassisSpeeds robotRelative) {
        return new RobotMotion() {
            @Override
            public Pose2d getPose() {
                return pose;
            }

            @Override
            public ChassisSpeeds getChassisSpeeds() {
                return robotRelative;
            }
        };
    }

    private static HybridTurretUtil.ShotSolution solve(RobotMotion motion, ShootMode mode) {
        return ShotSolutionSupplier.create(
                        motion, () -> kTarget, 10, Meters.of(0.001), kHub, () -> mode, () -> 0.0)
                .get();
    }

    @Test
    void driveIsTheMotionSourceTheBindingsPass() {
        assertTrue(RobotMotion.class.isAssignableFrom(Drive.class));
    }

    @Test
    void facingAwayDrivingForwardLeadsFarther() {
        // Drive reports (1, 0) robot-relative while facing 180 deg: moving away from the target.
        var motion = robot(new Pose2d(4.0, 4.0, Rotation2d.fromDegrees(180)), new ChassisSpeeds(1, 0, 0));
        var moving = solve(motion, ShootMode.FULL);
        var still = solve(motion, ShootMode.FULL_STATIC);
        assertTrue(
                moving.leadDistance().in(Meters) > still.leadDistance().in(Meters) + 0.5,
                "lead " + moving.leadDistance() + " vs still " + still.leadDistance());
    }

    @Test
    void facingSidewaysDrivingForwardLeadsClockwise() {
        var motion = robot(new Pose2d(4.0, 4.0, Rotation2d.fromDegrees(90)), new ChassisSpeeds(1, 0, 0));
        double delta =
                solve(motion, ShootMode.FULL).turretAzimuth().in(Radians)
                        - solve(motion, ShootMode.FULL_STATIC).turretAzimuth().in(Radians);
        assertTrue(delta < -0.1, "azimuth change " + delta);
    }

    @Test
    void solvesOncePerLoop() {
        double[] clock = {1.0};
        var motion = robot(new Pose2d(4.0, 4.0, Rotation2d.kZero), new ChassisSpeeds());
        var supplier =
                ShotSolutionSupplier.create(
                        motion, () -> kTarget, 10, Meters.of(0.001), kHub, () -> ShootMode.FULL, () -> clock[0]);
        var first = supplier.get();
        assertSame(first, supplier.get(), "same loop, same solution");
        clock[0] = 1.02;
        assertTrue(first != supplier.get(), "next loop re-solves");
    }
}
