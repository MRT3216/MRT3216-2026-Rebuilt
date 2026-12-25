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
    private int shotLoops;
    private int shotEnds;
    private int stops;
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
        shotLoops = 0;
        shotEnds = 0;
        stops = 0;
        gated =
                ArmedAutoShot.gate(
                        () -> canShoot,
                        Commands.run(() -> shotLoops++).finallyDo(() -> shotEnds++),
                        Commands.runOnce(() -> stops++));
        CommandScheduler.getInstance().schedule(gated);
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
    }

    @Test
    void disarmedNeverShootsAndKeepsItsPlaceInTheAuto() {
        step(50);
        assertEquals(0, shotLoops);
        assertTrue(gated.isScheduled(), "ending early would make the auto drive on too soon");
    }

    @Test
    void armedShoots() {
        canShoot = true;
        step(5);
        assertTrue(shotLoops > 0);
        assertEquals(0, stops);
    }

    @Test
    void armingDuringTheWaitStartsTheShot() {
        step(5);
        canShoot = true;
        step(5);
        assertTrue(shotLoops > 0);
    }

    @Test
    void disarmingStopsTheShooterAndArmingAgainDoesNotRestartIt() {
        canShoot = true;
        step(5);
        canShoot = false;
        step(3);
        assertEquals(1, shotEnds);
        assertEquals(1, stops);
        int loopsWhenStopped = shotLoops;
        canShoot = true;
        step(20);
        assertEquals(loopsWhenStopped, shotLoops);
        assertTrue(gated.isScheduled());
    }
}
