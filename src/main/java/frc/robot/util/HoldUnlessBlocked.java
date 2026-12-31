package frc.robot.util;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.BooleanSupplier;

/**
 * Button helper for hold-to-run commands that a safe-stop button must be able to block: the hold
 * starts only on a fresh press while the block is off, ends on release, and the release command
 * runs only if the hold was still running (so a safe-stop in between leaves everything stopped).
 */
public final class HoldUnlessBlocked {
    private HoldUnlessBlocked() {}

    /**
     * @param button the hold button
     * @param blocked true while the safe-stop is held; a press then does nothing
     * @param hold the command to run while held
     * @param afterRelease the command to run on release if {@code hold} was still running, or null;
     *     never runs while {@code blocked}
     */
    public static void bind(
            Trigger button, BooleanSupplier blocked, Command hold, Command afterRelease) {
        button.onTrue(
                Commands.runOnce(
                        () -> {
                            if (!blocked.getAsBoolean()) {
                                hold.schedule();
                            }
                        }));
        button.onFalse(
                Commands.runOnce(
                        () -> {
                            if (hold.isScheduled()) {
                                hold.cancel();
                                // Letting go in the same loop as the safe-stop also runs nothing,
                                // whichever of the two bindings runs first.
                                if (afterRelease != null && !blocked.getAsBoolean()) {
                                    afterRelease.schedule();
                                }
                            }
                        }));
    }
}
