package frc.robot.util.shooter;

import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.shooter.ShooterConstants.ShootMode;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Builds the memoized shot-solution supplier every shooting command reads. One solve per loop
 * (keyed by {@code clock}), shared by the turret, hood, flywheel, feed and telemetry commands.
 *
 * <p>FULL uses the moving-shot solver with the robot's measured robot-relative speeds, converted to
 * the field frame inside {@link HybridTurretUtil#computeMovingShotFromRobotSpeeds}; FULL_STATIC
 * uses the static solver.
 */
public final class ShotSolutionSupplier {
    private ShotSolutionSupplier() {}

    /**
     * The clock every shooting command keys its per-loop work on. {@link Timer#getTimestamp()}
     * reads {@code RobotController.getTime()}, which AdvantageKit pins to the cycle timestamp, so it
     * is constant within one robot loop (unlike {@code Timer.getFPGATimestamp()}, which keeps
     * moving). {@code ShotSolutionSupplierTest} checks it follows that time source.
     */
    public static final DoubleSupplier LOOP_CLOCK = Timer::getTimestamp;

    public static Supplier<HybridTurretUtil.ShotSolution> create(
            RobotMotion motion,
            Supplier<Translation3d> target,
            int refinementIterations,
            Distance convergenceEpsilon,
            ShootingLookupTable table,
            Supplier<ShootMode> shootMode,
            DoubleSupplier clock) {
        final HybridTurretUtil.ShotSolution[] cache = new HybridTurretUtil.ShotSolution[1];
        final double[] cacheTimestamp = {Double.NaN};

        return () -> {
            double now = clock.getAsDouble();
            if (cache[0] == null || now != cacheTimestamp[0]) {
                var pose = motion.getPose();
                if (shootMode.get() == ShootMode.FULL) {
                    cache[0] =
                            HybridTurretUtil.computeMovingShotFromRobotSpeeds(
                                    pose,
                                    motion.getChassisSpeeds(),
                                    target.get(),
                                    refinementIterations,
                                    convergenceEpsilon,
                                    table);
                } else {
                    cache[0] = HybridTurretUtil.computeStaticShot(pose, target.get(), table);
                }
                cacheTimestamp[0] = now;
            }
            return cache[0];
        };
    }
}
