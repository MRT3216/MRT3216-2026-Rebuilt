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
        // Both turret targets must see the same mode for one loop's shot: the mode is read once per
        // solution (the solution supplier returns a new object each loop), so a switch between the
        // two reads cannot let the gate accept home while the turret is told to leave it.
        final Object[] modeOwner = new Object[1];
        final ShootMode[] modeSnapshot = new ShootMode[1];
        Supplier<ShootMode> modeThisLoop =
                () -> {
                    var current = solution.get();
                    if (modeOwner[0] != current) {
                        modeOwner[0] = current;
                        modeSnapshot[0] = shootMode.get();
                    }
                    return modeSnapshot[0];
                };
        Supplier<Angle> feedAim =
                () ->
                        modeThisLoop.get() == ShootMode.FULL_STATIC
                                ? Degrees.of(homeDeg)
                                : solution.get().turretAzimuth();
        Supplier<Angle> turretCommand =
                () -> {
                    if (modeThisLoop.get() == ShootMode.FULL_STATIC) {
                        return Degrees.of(homeDeg);
                    }
                    double rawDeg = solution.get().turretAzimuth().in(Degrees);
                    double clampedDeg = inWindowDeg(rawDeg, minDeg, maxDeg);
                    Logger.recordOutput("HybridAiming/rawTurretAzimuthDeg", rawDeg);
                    Logger.recordOutput("HybridAiming/clampedTurretAzimuthDeg", clampedDeg);
                    // True only when the shot is outside the travel window, not when a reachable
                    // direction was merely re-expressed (-250 -> +110).
                    Logger.recordOutput(
                            "HybridAiming/turretClamped",
                            !FeedGate.reachable(rawDeg, minDeg, maxDeg));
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
        double inWindow = FeedGate.inWindowEquivalent(aimDeg, minDeg, maxDeg);
        if (!Double.isNaN(inWindow)) {
            return inWindow;
        }
        double toMin = Math.abs(FeedGate.angleErrorDeg(aimDeg, minDeg));
        double toMax = Math.abs(FeedGate.angleErrorDeg(aimDeg, maxDeg));
        return toMin < toMax ? minDeg : maxDeg;
    }
}
