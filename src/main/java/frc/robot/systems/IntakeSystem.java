package frc.robot.systems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.function.BooleanSupplier;
import frc.robot.subsystems.intake.IntakeConstants;
import frc.robot.subsystems.intake.IntakePivotSubsystem;
import frc.robot.subsystems.intake.IntakeRollersSubsystem;

/** Aggregated intake system (high-level grouping of intake subsystems). */
public class IntakeSystem {
    // region State

    public enum IntakeStates {
        Stowed,
        Deployed
    }

    private IntakeStates currentState;

    // endregion

    // region Subsystems

    public final IntakeRollersSubsystem intakeRollers;
    public final IntakePivotSubsystem intakePivot;

    // endregion

    // region Constructor

    /**
     * Constructs a new IntakeSystem with the given subsystems.
     *
     * @param intakeRoller the rollers subsystem used for intaking/feeding
     * @param intakeArm the pivot subsystem that deploys/stows the intake
     */
    public IntakeSystem(IntakeRollersSubsystem intakeRoller, IntakePivotSubsystem intakeArm) {
        this.intakeRollers = intakeRoller;
        this.intakePivot = intakeArm;
        this.currentState = IntakeStates.Stowed;
    }

    // endregion

    // region Public API — closed-loop (requires tuned PID/FF)

    /** Returns the current logical state of the intake. */
    public IntakeStates getState() {
        return currentState;
    }

    /**
     * Deploy if stowed, then run the intake rollers. The state check is deferred so it is evaluated
     * at runtime rather than at command-creation time.
     *
     * <p><b>Requires tuned pivot PID/FF.</b> For an untuned robot use {@link #dutyCycleIntake()}.
     *
     * @return a command to perform the intake action
     */
    public Command intake() {
        return Commands.either(
                        intakeRollers.intakeBalls(),
                        deploy().andThen(intakeRollers.intakeBalls()),
                        () -> currentState == IntakeStates.Deployed)
                .withName("Intake.Intake");
    }

    /**
     * Eject (reverse) the intake: deploy if needed and run rollers in reverse. The state check is
     * deferred so it is evaluated at runtime.
     *
     * <p><b>Requires tuned pivot PID/FF.</b>
     *
     * @return a command to perform the eject action
     */
    public Command eject() {
        return Commands.either(
                        intakeRollers.ejectBalls(),
                        deploy().andThen(intakeRollers.ejectBalls()),
                        () -> currentState == IntakeStates.Deployed)
                .withName("Intake.Eject");
    }

    /**
     * Agitate the intake by oscillating the pivot while running the rollers.
     *
     * <p><b>Requires tuned pivot PID/FF.</b> For an untuned robot use {@link #dutyCycleAgitate()}.
     *
     * @return a repeating agitation command
     */
    public Command agitate() {
        return intakeRollers
                .intakeBalls()
                .alongWith(
                        Commands.repeatingSequence(
                                intakePivot
                                        .set(0.12)
                                        .withTimeout(0.25)
                                        .andThen(intakePivot.set(-0.10).withTimeout(0.20))));
    }

    /**
     * Deploy the intake arm using positional control and update the logical state.
     *
     * <p>TODO: once PID/FF are tuned, verify kDeployedAngle reaches the correct physical position.
     *
     * @return a command that deploys the intake
     */
    public Command deploy() {
        return intakePivot
                .setAngle(IntakeConstants.Pivot.kDeployedAngle)
                .andThen(Commands.runOnce(() -> currentState = IntakeStates.Deployed))
                .withName("Intake.Deploy");
    }

    /**
     * Stow the intake arm using positional control and update the logical state. The state check is
     * deferred so it is evaluated at runtime.
     *
     * @return a command to move the intake to the stowed angle, or a no-op if already stowed
     */
    public Command stow() {
        return Commands.either(
                        intakePivot
                                .setAngle(IntakeConstants.Pivot.kStowedAngle)
                                .andThen(Commands.runOnce(() -> currentState = IntakeStates.Stowed))
                                .withName("Intake.Stow"),
                        Commands.none(),
                        () -> currentState == IntakeStates.Deployed)
                .withName("Intake.Stow");
    }

    // endregion

    // region Public API — duty-cycle (no PID/FF required)

    /**
     * Deploy the intake arm using a timed duty-cycle pulse, then run the intake rollers. No pivot
     * PID/FF gains are required — the arm drops under a fixed voltage for a fixed duration.
     *
     * <p>This is the "battle-tested" approach that works without tuned gains. Once the pivot PID/FF
     * is characterized, switch callers to {@link #intake()} for positional accuracy.
     *
     * @return a command to deploy via duty-cycle and run rollers
     */
    public Command dutyCycleIntake() {
        return Commands.either(
                        intakeRollers.intakeBalls(),
                        dutyCycleDeploy().andThen(intakeRollers.intakeBalls()),
                        () -> currentState == IntakeStates.Deployed)
                .withName("Intake.DutyCycleIntake");
    }

    /**
     * Eject (reverse) the intake using duty-cycle deploy: deploy if needed and run rollers in
     * reverse. No pivot PID/FF gains are required.
     *
     * @return a command to deploy via duty-cycle and run rollers in reverse
     */
    public Command dutyCycleEject() {
        return Commands.either(
                        intakeRollers.ejectBalls(),
                        dutyCycleDeploy().andThen(intakeRollers.ejectBalls()),
                        () -> currentState == IntakeStates.Deployed)
                .withName("Intake.DutyCycleEject");
    }

    /**
     * Agitate the intake by pulsing the pivot upward while running the rollers. No pivot PID/FF gains
     * are required.
     *
     * <p>Designed to be used when the arm is already deployed — the operator holds RT to intake, then
     * taps A to dislodge stuck balls. The pivot pulses upward at 25 % for 0.15 s, then pushes back
     * down at −6 % for 0.20 s. The lower soft limit is set to −5 ° (see {@code
     * IntakeConstants.Pivot.kSoftLimitMin}) so the SparkFlex firmware does not clamp the push-down
     * pulse at the 0 ° deployed position. Voltage compensation (12 V) and a 0.1 s open-loop ramp rate
     * smooth out the pulses. When the command ends (button released), the logical state is reset to
     * {@link IntakeStates#Stowed} so that the follow-up deploy command actually fires if needed.
     *
     * @return a repeating agitation command
     */
    public Command dutyCycleAgitate() {
        return intakeRollers
                .intakeBalls()
                .alongWith(
                        Commands.repeatingSequence(
                                intakePivot
                                        .set(0.10)
                                        .withTimeout(0.10)
                                        .andThen(intakePivot.set(-0.06).withTimeout(0.10))))
                .finallyDo(() -> currentState = IntakeStates.Stowed)
                .withName("Intake.DutyCycleAgitate");
    }

    /**
     * Deploy the intake arm using a timed duty-cycle pulse and update the logical state. Runs the
     * pivot at −20 % for 0.4 s (accounts for the 0.1 s open-loop ramp rate on the SparkFlex).
     *
     * @return a command that deploys the intake via duty-cycle
     */
    public Command dutyCycleDeploy() {
        return intakePivot
                .set(-0.20)
                .withTimeout(0.4)
                .andThen(Commands.runOnce(() -> currentState = IntakeStates.Deployed))
                .withName("Intake.DutyCycleDeploy");
    }

    // endregion

    // region Public API — profiled (roboRIO profile + feedforward)

    /** Profiled deploy to the deploy stop; the arm then rests on the stop. */
    public Command profiledDeploy() {
        return intakePivot
                .profiledMoveTo(IntakeConstants.Pivot.kDeployedAngle)
                .andThen(Commands.runOnce(() -> currentState = IntakeStates.Deployed))
                .withName("Intake.ProfiledDeploy");
    }

    /** Profiled stow. */
    public Command profiledStow() {
        return intakePivot
                .profiledMoveTo(IntakeConstants.Pivot.kStowedAngle)
                .andThen(Commands.runOnce(() -> currentState = IntakeStates.Stowed))
                .withName("Intake.ProfiledStow");
    }

    /**
     * Feed sweep: while {@code feeding} is true the arm rises slowly to stowed with a small wiggle,
     * pushing the last balls into the spindexer; it pauses when feeding pauses and holds at the top
     * when done. The state becomes Stowed at the start, so the next intake press re-deploys (and
     * takes the pivot back from this command).
     *
     * @param feeding true while balls are being fed to the shooter
     * @return a command that runs until another command takes the pivot
     */
    public Command feedSweep(BooleanSupplier feeding) {
        return Commands.runOnce(() -> currentState = IntakeStates.Stowed)
                .andThen(intakePivot.feedSweep(feeding))
                .withName("Intake.FeedSweep");
    }

    // endregion

    // region Public API — selected by IntakeConstants.Pivot.kUseProfiledControl

    private static boolean profiledOn() {
        return IntakeConstants.Pivot.kUseProfiledControl;
    }

    /** Deploy: profiled when enabled, otherwise the duty-cycle pulse. */
    public Command runDeploy() {
        return profiledOn() ? profiledDeploy() : dutyCycleDeploy();
    }

    /** Hold to intake: deploy if needed, then run the rollers. */
    public Command runIntake() {
        if (!profiledOn()) {
            return dutyCycleIntake();
        }
        return Commands.either(
                        intakeRollers.intakeBalls(),
                        profiledDeploy().andThen(intakeRollers.intakeBalls()),
                        () -> currentState == IntakeStates.Deployed)
                .withName("Intake.RunIntake");
    }

    /** Hold to eject: deploy if needed, then run the rollers in reverse. */
    public Command runEject() {
        if (!profiledOn()) {
            return dutyCycleEject();
        }
        return Commands.either(
                        intakeRollers.ejectBalls(),
                        profiledDeploy().andThen(intakeRollers.ejectBalls()),
                        () -> currentState == IntakeStates.Deployed)
                .withName("Intake.RunEject");
    }

    /**
     * Hold to agitate by hand: the feed sweep (always advancing while held) with the rollers
     * pulling in, or the duty-cycle bounce when profiled control is off.
     */
    public Command runAgitate() {
        if (!profiledOn()) {
            return dutyCycleAgitate();
        }
        return intakeRollers
                .intakeBalls()
                .alongWith(feedSweep(() -> true))
                .withName("Intake.RunAgitate");
    }

    // endregion

    // region Public API — common

    /** Convenience command to stop the rollers (persistent hold). */
    public Command stopRollers() {
        return intakeRollers.stopHold();
    }

    // endregion
}
