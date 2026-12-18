package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.util.ManualShotPresets.Preset;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Right stick click: steps the preset and confirms it with 1, 2 or 3 rumble ticks. */
class PresetCycleBindingTest {
    private static final int PORT = 3;
    private XboxControllerSim sim;
    private final List<double[]> rumbles = new ArrayList<>();

    private void step() {
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        CommandScheduler.getInstance().run();
    }

    private void click() {
        sim.setRightStickButton(true);
        step();
        sim.setRightStickButton(false);
        step();
    }

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize(500, 0));
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().getDefaultButtonLoop().clear();
        ManualShotPresets.onDisable();
        sim = new XboxControllerSim(PORT);
        sim.setRightStickButton(false);
        step();
        rumbles.clear();
        ManualShotPresets.bindCycle(new CommandXboxController(PORT).rightStick(), rumbles::add);
        step();
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().getDefaultButtonLoop().clear();
        ManualShotPresets.onDisable();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    @Test
    void clicksStepThePresetWithOneTwoThreeTicks() {
        double t = ManualShotPresets.kTickSec;
        click();
        assertEquals(Preset.MEDIUM, ManualShotPresets.selected());
        assertArrayEquals(new double[] {t, t, t}, rumbles.get(0));
        click();
        assertEquals(Preset.FAR, ManualShotPresets.selected());
        assertArrayEquals(new double[] {t, t, t, t, t}, rumbles.get(1));
        click();
        assertEquals(Preset.SHORT, ManualShotPresets.selected());
        assertArrayEquals(new double[] {t}, rumbles.get(2));
        assertEquals(3, rumbles.size());
    }

    @Test
    void holdingTheClickStepsOnlyOnce() {
        sim.setRightStickButton(true);
        for (int i = 0; i < 10; i++) {
            step();
        }
        assertEquals(Preset.MEDIUM, ManualShotPresets.selected());
        assertEquals(1, rumbles.size());
    }
}
