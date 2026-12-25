package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.constants.Constants;
import frc.robot.subsystems.shooter.FlywheelSubsystem;
import frc.robot.util.DemoMode;
import frc.robot.util.DemoShotControls;
import frc.robot.util.ManualShotPresets;
import frc.robot.util.ManualShotPresets.Preset;
import frc.robot.util.ManualShotPresetsTestAccess;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Presses the robot's real buttons, as {@link RobotContainer} binds them, on simulated hardware. */
class CrowdShotBindingTest {
    private static final CommandScheduler scheduler = CommandScheduler.getInstance();
    private static final BooleanPublisher commissionSwitch =
            NetworkTableInstance.getDefault().getBooleanTopic("Demo/ManualShotCommissioned").publish();

    private static DemoShotControls controls;
    private static FlywheelSubsystem flywheel;

    private final XboxControllerSim pad = new XboxControllerSim(0);

    /** One robot for the class: its motor controllers can be created only once per process. */
    @BeforeAll
    static void buildRobot() throws ReflectiveOperationException {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        var robot = new RobotContainer(Constants.Mode.REPLAY);
        controls = field(robot, "shotControls", DemoShotControls.class);
        flywheel = field(robot, "flywheelSubsystem", FlywheelSubsystem.class);
    }

    @AfterAll
    static void resumeTiming() {
        ManualShotPresetsTestAccess.restoreTestedList();
        SimHooks.resumeTiming();
    }

    @BeforeEach
    void setUp() {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setJoystickButtonCount(0, 10);
        DriverStationSim.setJoystickAxisCount(0, 6);
        DriverStationSim.setJoystickPOVCount(0, 1);
        pad.setPOV(-1);
        ManualShotPresetsTestAccess.approveCurrentNumbers();
        commissionSwitch.set(true);
        ManualShotPresets.onDisable();
        run(0.1);
    }

    @AfterEach
    void tearDown() {
        pad.setPOV(-1);
        pad.setBackButton(false);
        pad.setRightBumperButton(false);
        pad.setBButton(false);
        commissionSwitch.set(false);
        DemoMode.setArmed(false);
        DriverStationSim.setEnabled(false);
        runUntilRpm(0.0);
    }

    private static <T> T field(RobotContainer robot, String name, Class<T> type)
            throws ReflectiveOperationException {
        var f = RobotContainer.class.getDeclaredField(name);
        f.setAccessible(true);
        return type.cast(f.get(robot));
    }

    private static void run(double seconds) {
        for (int i = 0; i < Math.round(seconds / 0.02); i++) {
            DriverStationSim.notifyNewData();
            DriverStation.refreshData();
            ManualShotPresetsTestAccess.readSwitch();
            scheduler.run();
            SimHooks.stepTiming(0.02);
        }
    }

    /**
     * Runs robot loops until the flywheel's speed is close to the target. The simulated TalonFX
     * reports its speed in real time, not in the test's stepped time, so a fixed number of loops is
     * too short on a busy machine.
     */
    private static void runUntilRpm(double target) {
        long giveUp = System.nanoTime() + 20_000_000_000L;
        while (Math.abs(flywheel.getVelocityRPM() - target) > 60.0) {
            assertTrue(
                    System.nanoTime() < giveUp,
                    "flywheel at " + flywheel.getVelocityRPM() + " RPM, not " + target);
            run(0.02);
            try {
                Thread.sleep(2);
            } catch (InterruptedException e) {
                throw new IllegalStateException(e);
            }
        }
    }

    private static void assertShooting(Preset preset) {
        assertTrue(controls.isManualShotRunning());
        assertEquals(preset.rpm(), flywheel.getSetpointRPM(), 1.0, preset.name());
        runUntilRpm(preset.rpm());
    }

    private void tapDpad(int degrees) {
        pad.setPOV(degrees);
        run(0.06);
        pad.setPOV(-1);
        run(0.06);
    }

    private void releaseAndStop() {
        pad.setRightBumperButton(false);
        run(0.04);
        assertFalse(controls.isManualShotRunning());
        runUntilRpm(0.0);
    }

    private void arm() {
        pad.setBackButton(true);
        run(0.04);
        pad.setBackButton(false);
        run(0.04);
        assertTrue(DemoMode.isShooterArmed());
    }

    private void armAndHoldRb() {
        arm();
        pad.setRightBumperButton(true);
        run(1.0);
        assertShooting(Preset.SHORT);
    }

    private void assertStaysStopped() {
        assertFalse(controls.isManualShotRunning());
        runUntilRpm(0.0);
        run(2.0);
        assertFalse(controls.isManualShotRunning());
        runUntilRpm(0.0);
    }

    @Test
    void bStopsARunningCrowdShotAndDisarms() {
        armAndHoldRb();
        pad.setBButton(true);
        run(0.04);
        assertFalse(DemoMode.isShooterArmed());
        pad.setBButton(false);
        // RB is still held: nothing may start again.
        assertStaysStopped();
    }

    @Test
    void theFlywheelSpinsUpAgainForASecondShot() {
        armAndHoldRb();
        pad.setRightBumperButton(false);
        runUntilRpm(0.0);
        assertFalse(controls.isManualShotRunning());
        pad.setRightBumperButton(true);
        run(1.0);
        assertShooting(Preset.SHORT);
    }

    @Test
    void theDpadPicksThePresetThatRbShoots() {
        armAndHoldRb();
        // During a shot the D-pad changes only the next one.
        tapDpad(0);
        assertEquals(Preset.FAR, ManualShotPresets.selected());
        run(1.0);
        assertShooting(Preset.SHORT);
        releaseAndStop();
        int[] arrows = {180, 90, 0};
        Preset[] presets = {Preset.SHORT, Preset.MEDIUM, Preset.FAR};
        for (int i = 0; i < arrows.length; i++) {
            tapDpad(arrows[i]);
            assertEquals(presets[i], ManualShotPresets.selected());
            pad.setRightBumperButton(true);
            run(1.0);
            assertShooting(presets[i]);
            releaseAndStop();
        }
    }

    @Test
    void rbIsRefusedWhileTheDpadIsPressed() {
        arm();
        pad.setPOV(0);
        pad.setRightBumperButton(true);
        run(1.0);
        pad.setPOV(-1);
        run(1.0);
        assertFalse(controls.isManualShotRunning());
        runUntilRpm(0.0);
    }

    @Test
    void turningThePermissionOffStopsARunningCrowdShot() {
        armAndHoldRb();
        commissionSwitch.set(false);
        run(0.04);
        assertStaysStopped();
    }
}
