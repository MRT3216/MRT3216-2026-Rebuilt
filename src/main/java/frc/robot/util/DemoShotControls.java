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
 *   <li>Back arms/disarms, but not while B (safe-stop) is held.
 *   <li>RT starts the tag shot only on the press, and only if shooting is allowed, B is up and a
 *       tag is in view at that moment. The shot ends if shooting stops being allowed or B is held.
 *   <li>RB starts the manual shot the same way, without the tag condition.
 *   <li>LT aims at the tag only while RT and B are up and a tag is in view.
 * </ul>
 */
public class DemoShotControls {
    private boolean tagShotRunning = false;
    private boolean manualShotRunning = false;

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
            Command manualShot) {
        Trigger notSafeStop = b.negate();

        back.and(notSafeStop).onTrue(Commands.runOnce(toggleArmed));

        BooleanSupplier allowed = () -> canShoot.getAsBoolean() && !b.getAsBoolean();
        BooleanSupplier tagMayStart = () -> allowed.getAsBoolean() && hasTarget.getAsBoolean();

        rt.whileTrue(
                Commands.either(
                        tagShot
                                .until(() -> !allowed.getAsBoolean())
                                .beforeStarting(() -> tagShotRunning = true)
                                .finallyDo(() -> tagShotRunning = false),
                        Commands.none(),
                        tagMayStart));

        lt.and(rt.negate()).and(notSafeStop).and(hasTarget::getAsBoolean).whileTrue(tagAim);

        rb.whileTrue(
                Commands.either(
                        manualShot
                                .until(() -> !allowed.getAsBoolean())
                                .beforeStarting(() -> manualShotRunning = true)
                                .finallyDo(() -> manualShotRunning = false),
                        Commands.none(),
                        allowed));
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
