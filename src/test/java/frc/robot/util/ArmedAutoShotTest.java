package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class ArmedAutoShotTest {
    private boolean canShoot;
    private boolean shotDone;
    private int shotLoops;
    private int shotEnds;
    /** What the shooter motors were last told; they keep it until told otherwise, as on the robot. */
    private double output;

    private Command gated;

    private static void step(int loops) {
        for (int i = 0; i < loops; i++) {
            CommandScheduler.getInstance().run();
        }
    }

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize(500, 0));
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        CommandScheduler.getInstance().cancelAll();
        canShoot = false;
        shotDone = false;
        shotLoops = 0;
        shotEnds = 0;
        output = 0.0;
        Command shot =
                Commands.run(
                                () -> {
                                    shotLoops++;
                                    output = 1.0;
                                })
                        .until(() -> shotDone)
                        .finallyDo(() -> shotEnds++);
        gated = new ArmedAutoShot(() -> canShoot, shot, () -> output = 0.0);
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
    }

    private void start() {
        CommandScheduler.getInstance().schedule(gated);
    }

    @Test
    void disarmedNeverShootsAndKeepsItsPlaceInTheAuto() {
        start();
        step(50);
        assertEquals(0, shotLoops);
        assertTrue(gated.isScheduled(), "ending early would make the auto drive on too soon");
    }

    @Test
    void waitingToBeArmedStopsAMotorAnEarlierCommandLeftRunning() {
        output = 1.0;
        start();
        assertEquals(0.0, output, "stopped at the takeover");
        output = 1.0;
        step(1);
        assertEquals(0.0, output, "and on every loop of the wait");
    }

    @Test
    void armedShootsFromTheFirstLoop() {
        canShoot = true;
        start();
        step(5);
        assertEquals(5, shotLoops);
        assertEquals(1.0, output);
    }

    @Test
    void armingDuringTheWaitStartsTheShotThatLoop() {
        start();
        step(5);
        canShoot = true;
        step(1);
        assertEquals(1, shotLoops);
    }

    @Test
    void theLoopThatDisarmsRunsNoShotAndStopsTheMotors() {
        canShoot = true;
        start();
        step(5);
        canShoot = false;
        step(1);
        assertEquals(5, shotLoops);
        assertEquals(1, shotEnds);
        assertEquals(0.0, output);
    }

    @Test
    void armingAgainDoesNotRestartTheShot() {
        canShoot = true;
        start();
        step(5);
        canShoot = false;
        step(1);
        canShoot = true;
        step(20);
        assertEquals(5, shotLoops);
        assertEquals(1, shotEnds);
        assertEquals(0.0, output);
        assertTrue(gated.isScheduled());
    }

    @Test
    void endOfTheAutosTimerOrTheShotItselfStopsTheMotors() {
        canShoot = true;
        start();
        step(5);
        gated.cancel();
        assertEquals(1, shotEnds);
        assertEquals(0.0, output);

        start();
        step(5);
        shotDone = true;
        step(1);
        assertEquals(2, shotEnds);
        assertEquals(0.0, output);
        step(5);
        assertEquals(10, shotLoops - 1, "the finishing loop runs once, then nothing");
    }
}
