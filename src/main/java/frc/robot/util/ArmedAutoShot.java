package frc.robot.util;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.function.BooleanSupplier;

/** Makes an autonomous shot obey the demo arming rule that already covers the driver's buttons. */
public final class ArmedAutoShot {
    private ArmedAutoShot() {}

    /**
     * Holds {@code shot} back until {@code canShoot} is true, and stops the shooter if it turns false
     * mid-shot. After that it stays idle, so arming again does not restart the shot by surprise.
     *
     * <p>The result never ends early just because the shot is blocked: autos race the shot against a
     * timer, and ending would make the robot drive on to its next path too soon. With {@code canShoot}
     * always true (demo mode off) the shot runs as before, starting one loop (20 ms) later.
     *
     * @param canShoot whether shooting is allowed right now ({@link DemoMode#canShoot})
     * @param shot the aim-and-feed command
     * @param stop one-shot command that stops the flywheel and feeder; the mechanisms' default
     *     commands cannot do it because the running auto still owns them
     */
    public static Command gate(BooleanSupplier canShoot, Command shot, Command stop) {
        String name = shot.getName();
        return Commands.sequence(
                        Commands.waitUntil(canShoot), shot.onlyWhile(canShoot), stop, Commands.idle())
                .withName(name);
    }
}
