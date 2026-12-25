package frc.robot.util;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.shooter.FlywheelSubsystem;
import frc.robot.subsystems.shooter.HoodSubsystem;
import frc.robot.subsystems.shooter.KickerSubsystem;
import frc.robot.subsystems.shooter.SpindexerSubsystem;
import frc.robot.subsystems.shooter.TurretSubsystem;
import frc.robot.systems.ShooterSystem;
import java.util.List;
import java.util.function.Supplier;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * The whole crowd shot, from the RB button and the real dashboard switch to the motors: {@link
 * DemoShotControls}, {@link PresetShot}, {@link ShooterSystem#manualShot} and the real feeder
 * subsystems on simulated motors. The turret and hood always read on target, and the flywheel
 * remembers its last command, as its motor does.
 */
class PresetShotTest {
    private static final CommandScheduler scheduler = CommandScheduler.getInstance();
    private static final int PORT = 5;
    private static final double kFeedDelaySeconds = 0.5;
    private static final double kSettleSeconds = 2.0;
    private static final BooleanPublisher commissionSwitch =
            NetworkTableInstance.getDefault().getBooleanTopic("Demo/ManualShotCommissioned").publish();

    private static final class LatchingFlywheel extends FlywheelSubsystem {
        double commandedRpm = 0.0;

        @Override
        public Command setVelocity(Supplier<AngularVelocity> speed) {
            return run(() -> commandedRpm = speed.get().in(RPM));
        }

        @Override
        public void stopMotor() {
            commandedRpm = 0.0;
        }

        @Override
        public boolean atSpeed() {
            return commandedRpm > 10.0;
        }
    }

    private static LatchingFlywheel flywheel;
    private static KickerSubsystem kicker;
    private static SpindexerSubsystem spindexer;
    private static ShooterSystem shooter;
    private static PresetShot current;

    private XboxControllerSim sim;
    private boolean armed;
    private DemoShotControls controls;

    @BeforeAll
    static void create() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        flywheel = new LatchingFlywheel();
        kicker = new KickerSubsystem();
        spindexer = new SpindexerSubsystem();
        var turret =
                new TurretSubsystem() {
                    @Override
                    public Angle getPosition() {
                        return current.turretAngle();
                    }
                };
        var hood =
                new HoodSubsystem() {
                    @Override
                    public Angle getPosition() {
                        return current.hoodAngle();
                    }
                };
        // No default commands: the shot itself must stop everything.
        scheduler.unregisterSubsystem(flywheel, turret, hood);
        shooter = new ShooterSystem(flywheel, kicker, spindexer, turret, hood);
    }

    @AfterAll
    static void resume() {
        scheduler.unregisterAllSubsystems();
        ManualShotPresets.setTestedForTest(ManualShotPresets.kTested);
        SimHooks.resumeTiming();
    }

    @BeforeEach
    void setUp() {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        scheduler.cancelAll();
        scheduler.getDefaultButtonLoop().clear();
        sim = new XboxControllerSim(PORT);
        releaseButtons();
        commissionSwitch.set(false);
        ManualShotPresets.setTestedForTest(
                List.of(new ManualShotPresets.Snapshot(ManualShotPresets.Preset.SHORT, 0.0, 3.0, 2000.0)));
        ManualShotPresets.onDisable();
        armed = true;
        current = new PresetShot();
        run(kSettleSeconds);
    }

    @AfterEach
    void tearDown() {
        releaseButtons();
        commissionSwitch.set(false);
        scheduler.cancelAll();
        scheduler.getDefaultButtonLoop().clear();
        DriverStationSim.setEnabled(false);
        run(0.02);
    }

    private void releaseButtons() {
        sim.setRightBumperButton(false);
        sim.setBButton(false);
    }

    private static void run(double seconds) {
        for (int i = 0; i < Math.round(seconds / 0.02); i++) {
            DriverStationSim.notifyNewData();
            DriverStation.refreshData();
            ManualShotPresets.readSwitchForTest();
            scheduler.run();
            SimHooks.stepTiming(0.02);
        }
    }

    private static Command manualShot() {
        return shooter.manualShot(
                current::turretAngle, current::hoodAngle, current::flywheelSpeed, kFeedDelaySeconds);
    }

    /** The shot buttons, wired to the crowd shot as on the robot. */
    private void bindButtons() {
        var pad = new CommandXboxController(PORT);
        controls =
                new DemoShotControls(
                        pad.back(),
                        pad.b(),
                        pad.rightTrigger(),
                        pad.leftTrigger(),
                        pad.rightBumper(),
                        () -> armed,
                        () -> false,
                        () -> {},
                        Commands.none(),
                        Commands.none(),
                        () -> false,
                        current::start,
                        current::isLive,
                        manualShot());
        run(0.02);
    }

    private void holdRbUntilFeeding() {
        commissionSwitch.set(true);
        run(0.02);
        bindButtons();
        sim.setRightBumperButton(true);
        run(kFeedDelaySeconds + kSettleSeconds);
        assertTrue(controls.isManualShotRunning());
        assertShooting();
    }

    private static void assertShooting() {
        assertEquals(2000.0, flywheel.commandedRpm);
        assertTrue(spindexer.isFeeding(), "spindexer feeds");
        assertTrue(kicker.getVelocity().in(RPM) > 100.0, "kicker feeds");
    }

    private static void assertEverythingStopped() {
        assertEquals(0.0, flywheel.commandedRpm, "flywheel");
        assertEquals(0.0, spindexer.getVelocity().in(RPM), 10.0, "spindexer");
        assertEquals(0.0, kicker.getVelocity().in(RPM), 10.0, "kicker");
    }

    @Test
    void turningTheSwitchOffMidShotStopsEverythingAndItStaysStopped() {
        holdRbUntilFeeding();
        commissionSwitch.set(false);
        run(0.04);
        assertFalse(controls.isManualShotRunning());
        assertEquals(0.0, flywheel.commandedRpm);
        run(kSettleSeconds);
        assertEverythingStopped();
        // Permission again with RB still held: a fresh press is needed.
        commissionSwitch.set(true);
        run(kFeedDelaySeconds + kSettleSeconds);
        assertEverythingStopped();
    }

    @Test
    void theShotStopsWithoutPermissionEvenIfNothingCancelsIt() {
        commissionSwitch.set(true);
        run(0.02);
        assertTrue(current.start());
        Command shot = manualShot();
        scheduler.schedule(shot);
        run(kFeedDelaySeconds + kSettleSeconds);
        assertShooting();
        commissionSwitch.set(false);
        run(kSettleSeconds);
        assertTrue(shot.isScheduled());
        assertEverythingStopped();
    }

    @Test
    void safeStopAndDisarmStopARunningShot() {
        holdRbUntilFeeding();
        sim.setBButton(true);
        run(kSettleSeconds);
        assertEverythingStopped();
        releaseButtons();
        run(0.04);
        sim.setRightBumperButton(true);
        run(kFeedDelaySeconds + kSettleSeconds);
        assertShooting();
        armed = false;
        run(kSettleSeconds);
        assertEverythingStopped();
    }

    @Test
    void rbDoesNothingForAnUntestedPresetEvenWithPermission() {
        ManualShotPresets.setTestedForTest(List.of());
        commissionSwitch.set(true);
        run(0.02);
        bindButtons();
        sim.setRightBumperButton(true);
        run(kFeedDelaySeconds + kSettleSeconds);
        assertFalse(controls.isManualShotRunning());
        assertEverythingStopped();
    }

    @Test
    void rbDoesNothingWithoutPermission() {
        bindButtons();
        sim.setRightBumperButton(true);
        run(kFeedDelaySeconds + kSettleSeconds);
        assertFalse(controls.isManualShotRunning());
        assertEverythingStopped();
    }

    @Test
    void selectingAnotherPresetDoesNotChangeTheRunningShot() {
        holdRbUntilFeeding();
        ManualShotPresets.select(ManualShotPresets.Preset.FAR);
        run(0.1);
        assertShooting();
        assertEquals(Degrees.of(3.0), current.hoodAngle());
    }
}
