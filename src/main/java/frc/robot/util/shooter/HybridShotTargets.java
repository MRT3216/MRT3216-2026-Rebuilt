package frc.robot.util.shooter;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.subsystems.shooter.ShooterConstants.ShootMode;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * The three per-loop targets a hybrid shot derives from its solution. They are built together so
 * the wiring is one call in {@code ShooterSystem} and the difference between them is tested:
 *
 * <ul>
 *   <li>{@link #turretCommand}: what the turret is told to do, CLAMPED to its travel window.
 *   <li>{@link #feedAim}: the direction the shot actually needs, UNCLAMPED. The feed gate uses
 *       this, so a turret parked at a limit short of the shot never counts as aimed.
 *   <li>{@link #flywheel}: the model speed for the lead distance plus the RPM fudge, the same value
 *       the flywheel is commanded to and the feed gate checks.
 * </ul>
 *
 * In FULL_STATIC both turret targets are the home angle.
 */
public record HybridShotTargets(
        Supplier<Angle> turretCommand, Supplier<Angle> feedAim, Supplier<AngularVelocity> flywheel) {

    public static HybridShotTargets of(
            Supplier<HybridTurretUtil.ShotSolution> solution,
            Supplier<ShootMode> shootMode,
            double homeDeg,
            double minDeg,
            double maxDeg,
            DoubleSupplier fudgeRpm) {
        Supplier<Angle> feedAim =
                () ->
                        shootMode.get() == ShootMode.FULL_STATIC
                                ? Degrees.of(homeDeg)
                                : solution.get().turretAzimuth();
        Supplier<Angle> turretCommand =
                () -> {
                    if (shootMode.get() == ShootMode.FULL_STATIC) {
                        return Degrees.of(homeDeg);
                    }
                    double rawDeg = solution.get().turretAzimuth().in(Degrees);
                    double clampedDeg = inWindowDeg(rawDeg, minDeg, maxDeg);
                    Logger.recordOutput("HybridAiming/rawTurretAzimuthDeg", rawDeg);
                    Logger.recordOutput("HybridAiming/clampedTurretAzimuthDeg", clampedDeg);
                    Logger.recordOutput("HybridAiming/turretClamped", rawDeg != clampedDeg);
                    return Degrees.of(clampedDeg);
                };
        Supplier<AngularVelocity> flywheel =
                () ->
                        RPM.of(
                                ShooterModel.flywheelSpeedForDistance(solution.get().leadDistance())
                                                .in(RPM)
                                        + fudgeRpm.getAsDouble());
        return new HybridShotTargets(turretCommand, feedAim, flywheel);
    }

    /**
     * The turret angle to command for a needed direction: the direction itself or its +/-360
     * equivalent when one is inside [{@code minDeg}, {@code maxDeg}] (the same rule as {@link
     * FeedGate#reachable}), otherwise the travel limit nearer to it by wrapped angular distance,
     * so +160 and -200 (the same direction) always command the same limit.
     */
    public static double inWindowDeg(double aimDeg, double minDeg, double maxDeg) {
        if (!Double.isFinite(aimDeg)) {
            return MathUtil.clamp(0.0, minDeg, maxDeg);
        }
        double a = aimDeg % 360.0; // same normalization as FeedGate.reachable, so multi-turn
        // inputs (e.g. +830 = +110) resolve to the same in-window angle the gate accepts
        for (double candidate : new double[] {a, a + 360.0, a - 360.0}) {
            if (candidate >= minDeg && candidate <= maxDeg) {
                return candidate;
            }
        }
        double toMin = Math.abs(FeedGate.angleErrorDeg(aimDeg, minDeg));
        double toMax = Math.abs(FeedGate.angleErrorDeg(aimDeg, maxDeg));
        return toMin < toMax ? minDeg : maxDeg;
    }
}
