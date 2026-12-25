package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class HoldUnlessBlockedTest {
    private static final int PORT = 4;
    private XboxControllerSim sim;
    private Command hold;
    private Subsystem req;
    private int holdStarts;
    private int releaseRuns;
    private CommandXboxController pad;

    private void release() {
        sim.setAButton(false);
        sim.setBButton(false);
    }

    private void step() {
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        CommandScheduler.getInstance().run();
    }

    @BeforeEach
    void setUp() {
        assertEquals(true, HAL.initialize(500, 0));
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().getDefaultButtonLoop().clear();
        sim = new XboxControllerSim(PORT);
        release();
        step();
        pad = new CommandXboxController(PORT);
        holdStarts = 0;
        releaseRuns = 0;
        req = new SubsystemBase() {};
        hold = Commands.run(() -> {}, req).beforeStarting(() -> holdStarts++);
        Command after = Commands.runOnce(() -> releaseRuns++);
        HoldUnlessBlocked.bind(pad.a(), () -> pad.b().getAsBoolean(), hold, after);
        step();
    }

    @AfterEach
    void tearDown() {
        release();
        step();
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().getDefaultButtonLoop().clear();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
    }

    @Test
    void pressRunsHoldAndReleaseRunsAfter() {
        sim.setAButton(true);
        step();
        assertEquals(1, holdStarts);
        assertTrue(hold.isScheduled());
        sim.setAButton(false);
        step();
        assertFalse(hold.isScheduled());
        assertEquals(1, releaseRuns);
    }

    @Test
    void pressWhileBlockedDoesNothing() {
        sim.setBButton(true);
        step();
        sim.setAButton(true);
        step();
        assertEquals(0, holdStarts);
        sim.setAButton(false);
        step();
        assertEquals(0, releaseRuns);
    }

    @Test
    void releasingBlockWhileHeldDoesNotStartTheHold() {
        sim.setBButton(true);
        step();
        sim.setAButton(true);
        step();
        sim.setBButton(false);
        step();
        assertEquals(0, holdStarts);
    }

    /** Binds B the way the robot's safe-stop does: it takes the hold's subsystem. */
    private void bindSafeStop() {
        pad.b().onTrue(Commands.runOnce(() -> {}, req));
    }

    @Test
    void safeStopEndsTheHoldAndTheReleaseRunsNothing() {
        bindSafeStop();
        sim.setAButton(true);
        step();
        assertTrue(hold.isScheduled());
        sim.setBButton(true);
        step();
        assertFalse(hold.isScheduled());
        sim.setBButton(false);
        step();
        assertFalse(hold.isScheduled(), "still held, but it needs a fresh press");
        sim.setAButton(false);
        step();
        assertEquals(0, releaseRuns);
    }

    @Test
    void safeStopAndReleaseInTheSameLoopRunsNothing() {
        bindSafeStop(); // bound after the hold, so the release is handled first
        sim.setAButton(true);
        step();
        sim.setAButton(false);
        sim.setBButton(true);
        step();
        assertFalse(hold.isScheduled());
        assertEquals(0, releaseRuns);
    }
}
