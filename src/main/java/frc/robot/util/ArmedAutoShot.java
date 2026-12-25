package frc.robot.util;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.util.function.BooleanSupplier;

/**
 * Makes an autonomous shot obey the demo arming rule that already covers the driver's buttons.
 *
 * <p>The shot waits until {@code canShoot} is true. If that turns false mid-shot, the shot ends and
 * the shooter stops in that same loop, before the shot could feed again. After that it stays
 * stopped, so arming again does not restart the shot by surprise. On every loop the shot is not
 * running, the shooter motors are told to stop: the mechanisms' default commands cannot do that,
 * because the running auto owns them, and an earlier command may have left a motor running.
 *
 * <p>It never ends early just because the shot is blocked: autos race the shot against a timer, and
 * ending would make the robot drive on to its next path too soon.
 */
public final class ArmedAutoShot extends Command {
    private final BooleanSupplier canShoot;
    private final Command shot;
    private final Runnable stopMotors;
    private boolean started;
    private boolean running;

    /**
     * @param canShoot whether shooting is allowed right now ({@link DemoMode#canShoot})
     * @param shot the aim-and-feed command; its requirements must cover the motors {@code stopMotors}
     *     stops
     * @param stopMotors stops the flywheel and both feeders at once
     */
    public ArmedAutoShot(BooleanSupplier canShoot, Command shot, Runnable stopMotors) {
        this.canShoot = canShoot;
        this.shot = shot;
        this.stopMotors = stopMotors;
        CommandScheduler.getInstance().registerComposedCommands(shot);
        addRequirements(shot.getRequirements());
        setName(shot.getName());
    }

    @Override
    public void initialize() {
        started = false;
        running = false;
        stopMotors.run();
    }

    @Override
    public void execute() {
        boolean allowed = canShoot.getAsBoolean();
        if (running && !allowed) {
            endShot(true);
        }
        if (!started && allowed) {
            started = true;
            running = true;
            shot.initialize();
        }
        if (!running) {
            stopMotors.run();
            return;
        }
        shot.execute();
        if (shot.isFinished()) {
            endShot(false);
            stopMotors.run();
        }
    }

    @Override
    public void end(boolean interrupted) {
        if (running) {
            endShot(true);
        }
        stopMotors.run();
    }

    private void endShot(boolean interrupted) {
        running = false;
        shot.end(interrupted);
    }
}
