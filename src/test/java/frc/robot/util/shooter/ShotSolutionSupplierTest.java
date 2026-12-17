package frc.robot.util.shooter;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.SimHooks;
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

    @Test
    void productionClockSolvesOncePerRobotLoop() {
        // AdvantageKit sets RobotController's time source to its cycle timestamp. LOOP_CLOCK (what
        // ShooterSystem passes) must follow that source, not the free-running FPGA clock.
        assertTrue(HAL.initialize(500, 0));
        long[] cycleMicros = {5_000_000L};
        int[] solves = {0};
        var motion =
                new RobotMotion() {
                    @Override
                    public Pose2d getPose() {
                        solves[0]++;
                        return new Pose2d(4.0, 4.0, Rotation2d.kZero);
                    }

                    @Override
                    public ChassisSpeeds getChassisSpeeds() {
                        return new ChassisSpeeds();
                    }
                };
        SimHooks.pauseTiming();
        try {
            RobotController.setTimeSource(() -> cycleMicros[0]);
            var supplier =
                    ShotSolutionSupplier.create(
                            motion,
                            () -> kTarget,
                            10,
                            Meters.of(0.001),
                            kHub,
                            () -> ShootMode.FULL,
                            ShotSolutionSupplier.LOOP_CLOCK);
            // Five consumers in one loop (turret, hood, flywheel, feed, telemetry) while the FPGA
            // clock keeps moving underneath.
            for (int i = 0; i < 5; i++) {
                supplier.get();
                SimHooks.stepTiming(0.002);
            }
            assertEquals(1, solves[0], "one solve in the first loop");
            cycleMicros[0] += 20_000L;
            for (int i = 0; i < 5; i++) {
                supplier.get();
                SimHooks.stepTiming(0.002);
            }
            assertEquals(2, solves[0], "one more solve in the next loop");
        } finally {
            RobotController.setTimeSource(RobotController::getFPGATime);
            SimHooks.resumeTiming();
        }
    }

    @Test
    void oneSupplierFollowsAModeSwitchOnTheNextLoop() {
        double[] clock = {1.0};
        ShootMode[] mode = {ShootMode.FULL};
        var motion = robot(new Pose2d(4.0, 4.0, Rotation2d.fromDegrees(90)), new ChassisSpeeds(1, 0, 0));
        var supplier =
                ShotSolutionSupplier.create(
                        motion, () -> kTarget, 10, Meters.of(0.001), kHub, () -> mode[0], () -> clock[0]);
        double moving = supplier.get().turretAzimuth().in(Radians);
        double still = solve(motion, ShootMode.FULL_STATIC).turretAzimuth().in(Radians);
        assertTrue(Math.abs(moving - still) > 0.1, "the motion changes the aim");
        mode[0] = ShootMode.FULL_STATIC;
        clock[0] = 1.02;
        assertEquals(still, supplier.get().turretAzimuth().in(Radians), 1e-12, "static next loop");
    }
}
