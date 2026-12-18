package frc.robot.util;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.BooleanSupplier;

/**
 * The demo bot's shot-button rules, kept apart from the robot hardware so they can be tested with
 * a simulated controller and fake shot commands.
 *
 * <ul>
 *   <li>Back arms/disarms on its own press, but not while B (safe-stop) is held.
 *   <li>RT starts the tag shot only on the press, and only if shooting is allowed, B is up, a tag
 *       is in view and no manual shot is running. The shot ends on release, when shooting stops
 *       being allowed, or when the tag sighting is lost.
 *   <li>RB starts the manual shot the same way, without the tag condition, and not while a tag
 *       shot is running.
 *   <li>LT aims at the tag only while no shot is running, B is up and a tag is in view.
 * </ul>
 */
public class DemoShotControls {
    private boolean tagShotRunning = false;
    private boolean manualShotRunning = false;
    private boolean aimRunning = false;

    /**
     * @param back arm/disarm button
     * @param b safe-stop button
     * @param rt tag shot trigger
     * @param lt tag aim trigger
     * @param rb manual shot button
     * @param canShoot whether shooting is allowed right now (armed, or demo gating off)
     * @param hasTarget whether a recent tag sighting is available
     * @param toggleArmed arm/disarm action
     * @param tagShot builds the tag shot command (used once)
     * @param tagAim builds the aim-only command (used once)
     * @param presetButtonPressed true while any preset-select (D-pad) direction is pressed; an RB
     *     press in the same update is refused so the shot never uses a different preset than the one
     *     the driver is selecting
     * @param manualStart called once per RB press, only after every other condition passed: it
     *     validates the preset and takes its snapshot in one step, and returns false to refuse the
     *     press (so nothing is scheduled and no other command is interrupted)
     * @param manualLive live interlock for a running manual shot (for example the commissioning
     *     switch); when it turns false the shot ends. It must not look at the current preset
     *     selection, which may change during the shot.
     * @param manualShot builds the manual shot command (used once; takes its own preset snapshot)
     */
    public DemoShotControls(
            Trigger back,
            Trigger b,
            Trigger rt,
            Trigger lt,
            Trigger rb,
            BooleanSupplier canShoot,
            BooleanSupplier hasTarget,
            Runnable toggleArmed,
            Command tagShot,
            Command tagAim,
            BooleanSupplier presetButtonPressed,
            BooleanSupplier manualStart,
            BooleanSupplier manualLive,
            Command manualShot) {
        Trigger notSafeStop = b.negate();

        // Back arms only on its own press: releasing B while Back is held must not count as a press.
        back.onTrue(
                Commands.runOnce(
                        () -> {
                            if (!b.getAsBoolean()) {
                                toggleArmed.run();
                            }
                        }));

        BooleanSupplier allowed = () -> canShoot.getAsBoolean() && !b.getAsBoolean();

        // Shots are started from a one-off action on the button press, so a refused press never
        // reserves the shot subsystems or interrupts a shot that is already running. Each shot ends
        // when its button is released or shooting stops being allowed; the tag shot also ends when the
        // tag sighting is lost.
        Command tagShotRun =
                tagShot
                        .beforeStarting(() -> tagShotRunning = true)
                        .finallyDo(() -> tagShotRunning = false);
        Command manualShotRun =
                manualShot
                        .beforeStarting(() -> manualShotRunning = true)
                        .finallyDo(() -> manualShotRunning = false);

        // A running shot is cancelled by a trigger, which is polled before commands execute, so no
        // shot work runs on the cycle that detects a release, a disarm, B or a lost tag.
        new Trigger(
                        () ->
                                tagShotRunning
                                        && (!rt.getAsBoolean()
                                                || !allowed.getAsBoolean()
                                                || !hasTarget.getAsBoolean()))
                .onTrue(Commands.runOnce(tagShotRun::cancel));
        new Trigger(
                        () ->
                                manualShotRunning
                                        && (!rb.getAsBoolean()
                                                || !allowed.getAsBoolean()
                                                || !manualLive.getAsBoolean()))
                .onTrue(Commands.runOnce(manualShotRun::cancel));

        // One shot at a time: a press is refused while the other shot is running.
        rt.onTrue(
                Commands.runOnce(
                        () -> {
                            if (allowed.getAsBoolean()
                                    && hasTarget.getAsBoolean()
                                    && !manualShotRunning) {
                                tagShotRun.schedule();
                            }
                        }));
        rb.onTrue(
                Commands.runOnce(
                        () -> {
                            if (allowed.getAsBoolean()
                                    && !tagShotRunning
                                    && !presetButtonPressed.getAsBoolean()
                                    && manualStart.getAsBoolean()) {
                                manualShotRun.schedule();
                            }
                        }));

        // LT aims only while no shot is running and B is up; it resumes when the shot ends.
        lt.and(notSafeStop)
                .and(() -> !tagShotRunning && !manualShotRunning)
                .and(hasTarget::getAsBoolean)
                .whileTrue(
                        tagAim
                                .beforeStarting(() -> aimRunning = true)
                                .finallyDo(() -> aimRunning = false));
    }

    /**
     * The inputs that change what a manual shot would do or start a routine: any D-pad direction
     * (routines) and the right stick click (preset select). An RB press in the same update as one of
     * them is refused, so a shot never fires with a preset that is being changed.
     */
    public static BooleanSupplier presetInputs(
            edu.wpi.first.wpilibj2.command.button.CommandXboxController pad) {
        return () -> pad.getHID().getPOV() != -1 || pad.getHID().getRightStickButton();
    }

    /** True while the drivetrain should turn toward the tag: a tag shot or the LT aim is running. */
    public boolean isAimActive() {
        return tagShotRunning || aimRunning;
    }

    /** True only while the tag-shot command is actually running. */
    public boolean isTagShotRunning() {
        return tagShotRunning;
    }

    /** True only while the manual-shot command is actually running. */
    public boolean isManualShotRunning() {
        return manualShotRunning;
    }
}
