package frc.robot;

import static edu.wpi.first.units.Units.RPM;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.hardware.TalonFX;
import com.pathplanner.lib.auto.NamedCommands;
import com.revrobotics.spark.SparkFlex;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.constants.Constants;
import frc.robot.subsystems.intake.IntakePivotSubsystem;
import frc.robot.subsystems.intake.IntakeRollersSubsystem;
import frc.robot.subsystems.shooter.FlywheelSubsystem;
import frc.robot.subsystems.vision.TagTargetTracker;
import frc.robot.subsystems.vision.VisionIO.TagObservation;
import frc.robot.util.DemoMode;
import frc.robot.util.DemoShotControls;
import frc.robot.util.ManualShotPresets;
import frc.robot.util.ManualShotPresets.Preset;
import frc.robot.util.ManualShotPresetsTestAccess;
import java.util.Map;
import java.util.function.Consumer;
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
    private static TagTargetTracker tagTarget;
    private static TalonFX flywheelMotor;
    private static TalonFX rollerMotor;
    private static SparkFlex intakeArmMotor;

    private final XboxControllerSim pad = new XboxControllerSim(0);

    /** One robot for the class: its motor controllers can be created only once per process. */
    @BeforeAll
    static void buildRobot() throws ReflectiveOperationException {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        var robot = new RobotContainer(Constants.Mode.REPLAY);
        controls = field(robot, "shotControls", DemoShotControls.class);
        flywheel = field(robot, "flywheelSubsystem", FlywheelSubsystem.class);
        tagTarget = field(robot, "tagTarget", TagTargetTracker.class);
        flywheelMotor = field(flywheel, "leftMotor", TalonFX.class);
        rollerMotor =
                field(
                        field(robot, "intakeRollersSubsystem", IntakeRollersSubsystem.class),
                        "leftMotor",
                        TalonFX.class);
        intakeArmMotor =
                field(
                        field(robot, "intakePivotSubsystem", IntakePivotSubsystem.class),
                        "leftPivotMotor",
                        SparkFlex.class);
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
        pad.setLeftBumperButton(false);
        pad.setRightTriggerAxis(0.0);
        pad.setLeftTriggerAxis(0.0);
        pad.setAButton(false);
        pad.setYButton(false);
        commissionSwitch.set(false);
        DemoMode.setArmed(false);
        DriverStationSim.setEnabled(false);
        runUntilRpm(0.0);
    }

    private static <T> T field(Object owner, String name, Class<T> type)
            throws ReflectiveOperationException {
        var f = owner.getClass().getDeclaredField(name);
        f.setAccessible(true);
        return type.cast(f.get(owner));
    }

    /** The last speed or duty cycle the motor was told, read at once, without waiting for CAN. */
    private static double command(TalonFX motor) {
        ControlRequest request = motor.getAppliedControl();
        for (String field : new String[] {"Output", "Velocity"}) {
            try {
                return request.getClass().getField(field).getDouble(request);
            } catch (NoSuchFieldException e) {
                // The other kind of request.
            } catch (IllegalAccessException e) {
                throw new IllegalStateException(e);
            }
        }
        throw new IllegalStateException("unexpected request " + request);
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
        while (!(Math.abs(flywheel.getVelocityRPM() - target) <= 60.0)) {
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

    private static void seeTheTag() {
        tagTarget.update(
                new TagObservation[] {
                    new TagObservation(1, Timer.getFPGATimestamp(), new Transform3d(2.0, 0.0, 0.5, Rotation3d.kZero))
                });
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
        for (int i = 0; i < 100; i++) {
            run(0.02);
            assertFalse(controls.isManualShotRunning());
            assertEquals(0.0, command(flywheelMotor), "flywheel command");
        }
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

    private void assertIntakeAndShooterCommandedToStop(String when) {
        assertEquals(0.0, command(rollerMotor), "rollers, " + when);
        assertEquals(0.0, intakeArmMotor.get(), "intake arm, " + when);
        assertEquals(0.0, command(flywheelMotor), "flywheel, " + when);
    }

    @Test
    void bStopsIntakeAgitateAndEjectInTheSameLoop() {
        Map<String, Consumer<Boolean>> buttons =
                Map.of(
                        "LB", pad::setLeftBumperButton, "A", pad::setAButton, "Y", pad::setYButton);
        buttons.forEach(
                (name, button) -> {
                    button.accept(true);
                    run(1.0);
                    assertNotEquals(0.0, command(rollerMotor), name + " runs the rollers");
                    pad.setBButton(true);
                    run(0.02);
                    assertIntakeAndShooterCommandedToStop("B with " + name);
                    pad.setBButton(false);
                    for (int i = 0; i < 50; i++) {
                        run(0.02);
                        assertIntakeAndShooterCommandedToStop("after B, " + name + " still held");
                    }
                    button.accept(false);
                    run(0.1);
                    assertIntakeAndShooterCommandedToStop(name + " released");
                });
    }

    @Test
    void lettingGoOfIntakeOrEjectStopsTheMotorsInTheSameLoop() {
        Map<String, Consumer<Boolean>> buttons =
                Map.of("LB", pad::setLeftBumperButton, "Y", pad::setYButton);
        buttons.forEach(
                (name, button) -> {
                    button.accept(true);
                    run(1.0);
                    assertNotEquals(0.0, command(rollerMotor), name + " runs the rollers");
                    button.accept(false);
                    run(0.02);
                    assertIntakeAndShooterCommandedToStop(name + " released");
                });
    }

    @Test
    void theTagShotStopsTheFlywheelInTheLoopItEnds() {
        Map<String, Runnable> endings =
                Map.of(
                        "RT released", () -> pad.setRightTriggerAxis(0.0),
                        "Back disarms", () -> pad.setBackButton(true),
                        "B", () -> pad.setBButton(true));
        endings.forEach(
                (name, ending) -> {
                    arm();
                    seeTheTag();
                    pad.setRightTriggerAxis(1.0);
                    run(0.5);
                    assertTrue(controls.isTagShotRunning());
                    assertNotEquals(0.0, command(flywheelMotor), "RT spins up");
                    ending.run();
                    run(0.02);
                    assertFalse(controls.isTagShotRunning(), name);
                    assertEquals(0.0, command(flywheelMotor), name);
                    pad.setBButton(false);
                    pad.setBackButton(false);
                    for (int i = 0; i < 50; i++) {
                        run(0.02);
                        assertEquals(0.0, command(flywheelMotor), "after " + name);
                    }
                    pad.setRightTriggerAxis(0.0);
                    DemoMode.setArmed(false);
                    run(0.1);
                });
    }

    @Test
    void ltAimsWithoutTheFlywheelAndRtNeedsTheTagAndArming() {
        seeTheTag();
        pad.setLeftTriggerAxis(1.0);
        run(0.5);
        assertTrue(controls.isAimActive());
        assertEquals(0.0, command(flywheelMotor), "LT");
        pad.setLeftTriggerAxis(0.0);
        pad.setRightTriggerAxis(1.0);
        run(0.5);
        assertFalse(controls.isTagShotRunning(), "disarmed");
        pad.setRightTriggerAxis(0.0);
        arm();
        run(11.0); // the last sighting is now too old
        pad.setRightTriggerAxis(1.0);
        run(0.5);
        assertFalse(controls.isTagShotRunning(), "no tag");
        assertEquals(0.0, command(flywheelMotor));
    }

    /** The real auto command, taking over from a command that left the flywheel running. */
    @Test
    void theAutoShotStaysStoppedUntilArmedAndStopsInTheLoopItIsDisarmed() {
        Command auto =
                flywheel
                        .setVelocity(RPM.of(2000))
                        .withTimeout(0.5)
                        .andThen(NamedCommands.getCommand("Aim and Shoot"));
        scheduler.schedule(auto);
        run(0.4);
        assertNotEquals(0.0, command(flywheelMotor));
        run(0.2);
        for (int i = 0; i < 50; i++) {
            run(0.02);
            assertEquals(0.0, command(flywheelMotor), "disarmed");
        }
        DemoMode.setArmed(true);
        run(0.1);
        assertNotEquals(0.0, command(flywheelMotor), "armed");
        DemoMode.setArmed(false);
        run(0.02);
        assertEquals(0.0, command(flywheelMotor), "disarmed mid-shot");
        assertTrue(auto.isScheduled());
        auto.cancel();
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
