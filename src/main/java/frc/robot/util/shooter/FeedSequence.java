package frc.robot.util.shooter;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * The shift-gated feed command, built from injected parts so the scheduler-level behavior is unit
 * tested with fake feeders. {@code ShooterSystem} passes the real spindexer and kicker.
 *
 * <p>After the one-time kicker clear, every loop asks {@link FeedGate} once, before either feeder
 * runs, and both feeder setpoints come from that one stored decision, read in their own {@code
 * execute}. So no feeder ever runs on an older decision: a burst starts on the loop readiness is
 * earned and stops on the loop permission or aim is lost.
 */
public final class FeedSequence {
    private FeedSequence() {}

    /** Measurements read from the mechanisms' logged inputs this loop. */
    public interface Measurements {
        Angle turretAngle();

        Angle hoodAngle();

        AngularVelocity flywheelVelocity();
    }

    /** Permission flags read this loop. */
    public interface Permission {
        boolean demoMode();

        boolean shiftActive();
    }

    /**
     * Builds this loop's gate sample (the aim counts as reachable only inside [{@code minAimDeg},
     * {@code maxAimDeg}]). The hood target is taken from the shot solution and the turret
     * and flywheel targets from what the command computes this loop: no subsystem setpoint enters.
     */
    public static FeedGate.Sample sample(
            Permission permission,
            HybridTurretUtil.ShotSolution shot,
            Angle aimDirection,
            double minAimDeg,
            double maxAimDeg,
            AngularVelocity flywheelTarget,
            Measurements measured,
            double nowSeconds) {
        return new FeedGate.Sample(
                permission.demoMode(),
                permission.shiftActive(),
                shot.isValid(),
                measured.turretAngle().in(Degrees),
                aimDirection.in(Degrees),
                FeedGate.reachable(aimDirection.in(Degrees), minAimDeg, maxAimDeg),
                measured.hoodAngle().in(Degrees),
                shot.hoodAngle().in(Degrees),
                measured.flywheelVelocity().in(RPM),
                flywheelTarget.in(RPM),
                nowSeconds);
    }

    /**
     * @param clear runs once at the start (kicker clear)
     * @param gate the feed gate (reset when the sequence starts)
     * @param permission demo mode and hub-shift flags
     * @param solution the memoized shot solution
     * @param aimDirection the robot-relative turret direction the shot needs, unclamped
     * @param minAimDeg lower end of the turret's travel window (robot-relative degrees)
     * @param maxAimDeg upper end of the turret's travel window
     * @param flywheelTarget the flywheel speed the command is commanding
     * @param measured the mechanisms' measurements
     * @param spindexerFeed makes the spindexer command that feeds on loops the supplier is true
     * @param kickerFeed makes the kicker command that feeds on loops the supplier is true
     * @param stopFeeders sends 0 to both feeders; run when the sequence ends for any reason, so a
     *     cancelled burst stops that loop instead of waiting for the default commands
     * @param clock timestamp in seconds for the readiness hold (read once per loop)
     */
    public static Command create(
            Command clear,
            FeedGate gate,
            Permission permission,
            Supplier<HybridTurretUtil.ShotSolution> solution,
            Supplier<Angle> aimDirection,
            double minAimDeg,
            double maxAimDeg,
            Supplier<AngularVelocity> flywheelTarget,
            Measurements measured,
            Function<BooleanSupplier, Command> spindexerFeed,
            Function<BooleanSupplier, Command> kickerFeed,
            Runnable stopFeeders,
            DoubleSupplier clock) {
        // The decision runs as the FIRST child of the parallel group, so it executes before both
        // feeders in every scheduler loop (ParallelCommandGroup keeps insertion order). Both feeders
        // then read the same stored decision: they cannot disagree, whatever the clock does.
        final boolean[] feed = {false};
        Command decide =
                Commands.run(
                        () -> {
                            var s =
                                    sample(
                                            permission,
                                            solution.get(),
                                            aimDirection.get(),
                                            minAimDeg,
                                            maxAimDeg,
                                            flywheelTarget.get(),
                                            measured,
                                            clock.getAsDouble());
                            feed[0] = gate.update(s);
                            Logger.recordOutput(
                                    "Shooter/Feed/TurretErrorDeg",
                                    FeedGate.angleErrorDeg(s.turretMeasuredDeg(), s.turretAimDeg()));
                            Logger.recordOutput(
                                    "Shooter/Feed/HoodErrorDeg", s.hoodMeasuredDeg() - s.hoodTargetDeg());
                            Logger.recordOutput(
                                    "Shooter/Feed/FlywheelErrorRPM",
                                    s.flywheelMeasuredRpm() - s.flywheelTargetRpm());
                            Logger.recordOutput("Shooter/Feed/Feeding", feed[0]);
                        });
        BooleanSupplier feedThisLoop = () -> feed[0];

        // Stop both feeders the moment the sequence takes them over: during the kicker clear the
        // spindexer is owned here but not yet driven, so a setpoint latched by an earlier command
        // must not keep running until the first feed decision.
        return Commands.runOnce(stopFeeders)
                .andThen(clear)
                .andThen(
                        Commands.runOnce(
                                () -> {
                                    gate.reset();
                                    feed[0] = false;
                                }),
                        Commands.parallel(
                                decide, spindexerFeed.apply(feedThisLoop), kickerFeed.apply(feedThisLoop)))
                .finallyDo(
                        () -> {
                            feed[0] = false;
                            stopFeeders.run();
                            Logger.recordOutput("Shooter/Feed/Feeding", false);
                        })
                .withName("FeedSequence");
    }
}
