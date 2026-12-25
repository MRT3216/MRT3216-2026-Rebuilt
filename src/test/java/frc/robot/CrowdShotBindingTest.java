package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.hardware.TalonFX;
import com.pathplanner.lib.auto.NamedCommands;
import com.revrobotics.spark.SparkBase;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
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
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.constants.Constants;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.Module;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.intake.IntakePivotSubsystem;
import frc.robot.subsystems.intake.IntakeRollersSubsystem;
import frc.robot.subsystems.shooter.FlywheelSubsystem;
import frc.robot.subsystems.shooter.KickerSubsystem;
import frc.robot.subsystems.shooter.SpindexerSubsystem;
import frc.robot.subsystems.shooter.TurretSubsystem;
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

    private static RobotContainer robot;
    private static DemoShotControls controls;
    private static FlywheelSubsystem flywheel;
    private static TagTargetTracker tagTarget;
    private static TalonFX flywheelMotor;
    private static TalonFX rollerMotor;
    private static SparkBase intakeArmMotor;
    private static SparkBase kickerMotor;
    private static SparkBase spindexerMotor;
    private static TurretSubsystem turret;
    private static final RecordingModule frontLeft = new RecordingModule();

    private final XboxControllerSim pad = new XboxControllerSim(0);

    /** One robot for the class: its motor controllers can be created only once per process. */
    @BeforeAll
    static void buildRobot() throws ReflectiveOperationException, InterruptedException {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        robot = new RobotContainer(Constants.Mode.REPLAY);
        waitForPhoenixToFinishStarting();
        DemoMode.periodic(); // the first robot loop
        SimHooks.stepTiming(10.1); // no shooting for this long after the code starts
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
                        SparkBase.class);
        kickerMotor =
                field(
                        field(robot, "kickerSubsystem", KickerSubsystem.class),
                        "motorController",
                        SparkBase.class);
        spindexerMotor =
                field(
                        field(robot, "spindexerSubsystem", SpindexerSubsystem.class),
                        "motorController",
                        SparkBase.class);
        turret = field(robot, "turretSubsystem", TurretSubsystem.class);
        field(field(robot, "drive", Drive.class), "modules", Module[].class)[0] =
                new Module(frontLeft, 0, TunerConstants.FrontLeft);
    }

    /**
     * Waits out a fault in CTRE's Phoenix 6 library (seen in 26.3.0), not in the robot code. About 3 s
     * after its start, a thread of the library sends the motor's current request again. If the robot
     * code changes the kind of request at that moment (a speed to a stop, for example), the old
     * request stays on the bus beside the new one, and the simulated flywheel keeps following it. A
     * program with only CTRE's library does the same. Real time, because the library ignores the
     * test's paused clock.
     */
    private static void waitForPhoenixToFinishStarting() throws InterruptedException {
        Thread.sleep(5000);
    }

    /** The front-left wheel, keeping what the drivetrain last told it. */
    private static class RecordingModule implements ModuleIO {
        private double wheelSpeed;
        private Rotation2d angle = Rotation2d.kZero;

        @Override
        public void setDriveVelocity(double radPerSec) {
            wheelSpeed = radPerSec;
        }

        @Override
        public void setTurnPosition(Rotation2d rotation) {
            angle = rotation;
        }

        /** Positive when this wheel turns the robot left, negative when right, 0 when still. */
        double turning() {
            return wheelSpeed * (angle.getSin() - angle.getCos());
        }
    }

    @AfterAll
    static void removeRobot() throws IllegalAccessException {
        scheduler.cancelAll();
        scheduler.getDefaultButtonLoop().clear();
        for (var f : RobotContainer.class.getDeclaredFields()) {
            f.setAccessible(true);
            if (f.get(robot) instanceof Subsystem subsystem) {
                scheduler.unregisterSubsystem(subsystem);
            }
        }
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

    /** The set point the feeder was last given: a speed while it feeds, 0 once it is stopped. */
    private static double command(SparkBase feeder) {
        return feeder.getClosedLoopController().getSetpoint();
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
                    "flywheel at "
                            + flywheel.getVelocityRPM()
                            + " RPM, not "
                            + target
                            + "; request "
                            + flywheelMotor.getAppliedControl()
                            + ", volts "
                            + flywheelMotor.getMotorVoltage().refresh()
                            + ", manual shot "
                            + controls.isManualShotRunning());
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
        seeTheTag(2.0, 0.0);
    }

    /** The tag this far ahead of the robot and to its left, in meters. */
    private static void seeTheTag(double ahead, double left) {
        tagTarget.update(
                new TagObservation[] {
                    new TagObservation(1, Timer.getFPGATimestamp(), new Transform3d(ahead, left, 0.5, Rotation3d.kZero))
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

    private static void assertShooterCommandedToStop(String when) {
        assertEquals(0.0, command(flywheelMotor), "flywheel, " + when);
        assertEquals(0.0, command(kickerMotor), "kicker, " + when);
        assertEquals(0.0, command(spindexerMotor), "spindexer, " + when);
    }

    private void assertStaysStopped() {
        assertFalse(controls.isManualShotRunning());
        for (int i = 0; i < 100; i++) {
            run(0.02);
            assertFalse(controls.isManualShotRunning());
            assertShooterCommandedToStop("stays stopped");
        }
        runUntilRpm(0.0);
    }

    @Test
    void bStopsARunningCrowdShotAndDisarms() {
        armAndHoldRb();
        pad.setBButton(true);
        run(0.02);
        assertFalse(DemoMode.isShooterArmed());
        assertFalse(controls.isManualShotRunning());
        assertShooterCommandedToStop("B");
        pad.setBButton(false);
        // RB is still held: nothing may start again.
        assertStaysStopped();
    }

    private void assertIntakeAndShooterCommandedToStop(String when) {
        assertEquals(0.0, command(rollerMotor), "rollers, " + when);
        assertEquals(0.0, intakeArmMotor.get(), "intake arm, " + when);
        assertShooterCommandedToStop(when);
    }

    private static void assertRuns(String button) {
        assertNotEquals(0.0, command(rollerMotor), button + " runs the rollers");
        if (button.equals("Y")) {
            assertNotEquals(0.0, command(kickerMotor), "Y reverses the kicker");
            assertNotEquals(0.0, command(spindexerMotor), "Y reverses the spindexer");
        }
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
                    assertRuns(name);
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
                    assertRuns(name);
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
                    assertShooterCommandedToStop(name);
                    pad.setBButton(false);
                    pad.setBackButton(false);
                    for (int i = 0; i < 50; i++) {
                        run(0.02);
                        assertShooterCommandedToStop("after " + name);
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

    @Test
    void ltAimsTheTurretAtTheTagAndTurnsTheDrivetrainWhenTheTurretCannotReachIt() {
        for (double side : new double[] {1.0, -1.0}) {
            seeTheTag(2.0, side);
            pad.setLeftTriggerAxis(1.0);
            run(1.0);
            // atan(1 m / 2 m), give or take the turret's own offset from the robot's center.
            assertEquals(
                    side * 26.6, turret.getPosition().in(Degrees), 8.0, "turret, tag at " + side);
            assertEquals(0.0, frontLeft.turning(), 1e-6, "the turret can reach it alone");
            // Behind the robot, on the same side.
            seeTheTag(-2.0, side);
            run(0.5);
            assertEquals(side, Math.signum(frontLeft.turning()), "drivetrain, tag at " + side);
            pad.setLeftTriggerAxis(0.0);
            run(0.04);
            assertEquals(0.0, frontLeft.turning(), 1e-6, "LT released");
        }
    }

    @Test
    void rbNeedsTestedNumbersAndThePermissionSwitch() {
        arm();
        ManualShotPresetsTestAccess.restoreTestedList();
        assertRbDoesNothing("the list in the code, empty until the block test");
        ManualShotPresetsTestAccess.approveOtherNumbers();
        assertRbDoesNothing("tested with other numbers");
        ManualShotPresetsTestAccess.approveCurrentNumbers();
        commissionSwitch.set(false);
        assertRbDoesNothing("permission switch off");
        commissionSwitch.set(true);
        run(0.04);
        pad.setRightBumperButton(true);
        run(0.04);
        assertTrue(controls.isManualShotRunning(), "tested and permitted");
    }

    private void assertRbDoesNothing(String why) {
        run(0.04);
        pad.setRightBumperButton(true);
        assertNoShotFor(0.5, why);
        pad.setRightBumperButton(false);
        assertNoShotFor(0.1, why);
    }

    /** Checks every loop, so a shot that starts and stops again is caught too. */
    private static void assertNoShotFor(double seconds, String why) {
        for (int i = 0; i < Math.round(seconds / 0.02); i++) {
            run(0.02);
            assertFalse(controls.isManualShotRunning(), why);
            assertShooterCommandedToStop(why);
        }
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
        assertNoShotFor(1.0, "D-pad pressed");
        pad.setPOV(-1);
        assertNoShotFor(1.0, "D-pad released, RB still held");
    }

    @Test
    void turningThePermissionOffStopsARunningCrowdShot() {
        armAndHoldRb();
        commissionSwitch.set(false);
        run(0.02);
        assertStaysStopped();
    }
}
