package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.spark.SparkBase;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.constants.Constants;
import frc.robot.subsystems.vision.TagTargetTracker;
import frc.robot.subsystems.vision.VisionIO.TagObservation;
import frc.robot.util.DemoMode;
import frc.robot.util.DemoShotControls;
import frc.robot.util.ManualShotPresetsTestAccess;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/**
 * The robot code restarts while the robot is enabled and the driver is already holding Back, RT and
 * RB. This is the first and only robot built in its process, as after a real restart.
 */
class CodeRestartTest {
    private final XboxControllerSim pad = new XboxControllerSim(0);
    private DemoShotControls controls;
    private TagTargetTracker tagTarget;
    private TalonFX flywheel;
    private SparkBase kicker;
    private SparkBase spindexer;

    @BeforeAll
    static void startSimulation() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
    }

    @AfterAll
    static void cleanUp() {
        CommandScheduler.getInstance().cancelAll();
        ManualShotPresetsTestAccess.restoreTestedList();
        SimHooks.resumeTiming();
    }

    @Test
    void heldButtonsDoNothingDuringTheWaitNorWhenItEnds() throws ReflectiveOperationException {
        var permission =
                NetworkTableInstance.getDefault().getBooleanTopic("Demo/ManualShotCommissioned").publish();
        permission.set(true);
        ManualShotPresetsTestAccess.approveCurrentNumbers();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setJoystickButtonCount(0, 10);
        DriverStationSim.setJoystickAxisCount(0, 6);
        DriverStationSim.setJoystickPOVCount(0, 1);
        pad.setPOV(-1);
        pad.setBackButton(true);
        pad.setRightTriggerAxis(1.0);
        pad.setRightBumperButton(true);
        // The driver station data is first read in the first loop, so the held buttons look like new
        // presses there. That is the worst case.
        var robot = new RobotContainer(Constants.Mode.REPLAY);
        controls = (DemoShotControls) field(robot, "shotControls");
        tagTarget = (TagTargetTracker) field(robot, "tagTarget");
        flywheel = (TalonFX) field(field(robot, "flywheelSubsystem"), "leftMotor");
        kicker = (SparkBase) field(field(robot, "kickerSubsystem"), "motorController");
        spindexer = (SparkBase) field(field(robot, "spindexerSubsystem"), "motorController");

        assertNothingShootsFor(9.9, "held from before the start");
        assertFalse(DemoMode.isShooterArmed());
        // A fresh Back press is refused too, and does not count later.
        pad.setBackButton(false);
        loop();
        pad.setBackButton(true);
        loop();
        assertFalse(DemoMode.isShooterArmed(), "Back pressed just before the wait ends");
        assertNothingShootsFor(3.0, "still held when the wait ends");
        assertFalse(DemoMode.isShooterArmed());

        pad.setBackButton(false);
        loop();
        pad.setBackButton(true);
        loop();
        assertTrue(DemoMode.isShooterArmed(), "a new Back press after the wait arms");
        assertNothingShootsFor(1.0, "armed, RT and RB still held from the start");

        pad.setRightTriggerAxis(0.0);
        loop();
        pad.setRightTriggerAxis(1.0);
        loop();
        loop();
        assertTrue(controls.isTagShotRunning(), "a new RT press shoots");
    }

    private void assertNothingShootsFor(double seconds, String when) {
        for (int i = 0; i < Math.round(seconds / 0.02); i++) {
            loop();
            assertFalse(controls.isTagShotRunning(), when);
            assertFalse(controls.isManualShotRunning(), when);
            assertFalse(flywheel.getAppliedControl() instanceof VelocityVoltage, "flywheel, " + when);
            if (flywheel.getAppliedControl() instanceof DutyCycleOut request) {
                assertEquals(0.0, request.Output, "flywheel, " + when);
            }
            assertEquals(0.0, kicker.getClosedLoopController().getSetpoint(), "kicker, " + when);
            assertEquals(0.0, spindexer.getClosedLoopController().getSetpoint(), "spindexer, " + when);
        }
    }

    /** One robot loop, in the order of Robot.robotPeriodic, with the tag in view. */
    private void loop() {
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        ManualShotPresetsTestAccess.readSwitch();
        tagTarget.update(
                new TagObservation[] {
                    new TagObservation(
                            1, Timer.getFPGATimestamp(), new Transform3d(2.0, 0.0, 0.5, Rotation3d.kZero))
                });
        CommandScheduler.getInstance().run();
        DemoMode.periodic();
        SimHooks.stepTiming(0.02);
    }

    private static Object field(Object owner, String name) throws ReflectiveOperationException {
        var f = owner.getClass().getDeclaredField(name);
        f.setAccessible(true);
        return f.get(owner);
    }
}
