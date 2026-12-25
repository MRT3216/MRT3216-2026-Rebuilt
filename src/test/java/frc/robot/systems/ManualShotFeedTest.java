package frc.robot.systems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.shooter.FlywheelSubsystem;
import frc.robot.subsystems.shooter.HoodSubsystem;
import frc.robot.subsystems.shooter.KickerSubsystem;
import frc.robot.subsystems.shooter.SpindexerSubsystem;
import frc.robot.subsystems.shooter.TurretSubsystem;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Runs the real {@link ShooterSystem#manualShot} with the real feeder subsystems on simulated
 * motors, which keep their last speed until told otherwise, as on the robot. The test sets where
 * the turret and hood are and whether the flywheel is at speed.
 */
class ManualShotFeedTest {
    private static final CommandScheduler scheduler = CommandScheduler.getInstance();
    private static final double kFeedDelaySeconds = 0.5;
    /** Long enough for a feeder to reach its speed or coast to a stop. */
    private static final double kSettleSeconds = 2.0;

    private static double turretDeg;
    private static double hoodDeg;
    private static boolean flywheelAtSpeed;

    private static KickerSubsystem kicker;
    private static SpindexerSubsystem spindexer;
    private static ShooterSystem shooter;

    private Command shot;

    @BeforeAll
    static void create() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        kicker = new KickerSubsystem();
        spindexer = new SpindexerSubsystem();
        var flywheel =
                new FlywheelSubsystem() {
                    @Override
                    public boolean atSpeed() {
                        return flywheelAtSpeed;
                    }
                };
        var turret =
                new TurretSubsystem() {
                    @Override
                    public Angle getPosition() {
                        return Degrees.of(turretDeg);
                    }
                };
        var hood =
                new HoodSubsystem() {
                    @Override
                    public Angle getPosition() {
                        return Degrees.of(hoodDeg);
                    }
                };
        scheduler.unregisterSubsystem(flywheel, turret, hood);
        kicker.setDefaultCommand(kicker.stopHold());
        spindexer.setDefaultCommand(spindexer.stopHold());
        shooter = new ShooterSystem(flywheel, kicker, spindexer, turret, hood);
    }

    @AfterAll
    static void resume() {
        scheduler.unregisterAllSubsystems();
        SimHooks.resumeTiming();
    }

    @BeforeEach
    void setUp() {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        scheduler.cancelAll();
        run(kSettleSeconds);
        turretDeg = 20.0;
        hoodDeg = 10.0;
        flywheelAtSpeed = true;
        shot =
                shooter.manualShot(
                        () -> Degrees.of(20.0), () -> Degrees.of(10.0), () -> RPM.of(2000), kFeedDelaySeconds);
    }

    @AfterEach
    void tearDown() {
        scheduler.cancelAll();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
    }

    private static void run(double seconds) {
        for (int i = 0; i < Math.round(seconds / 0.02); i++) {
            DriverStationSim.notifyNewData();
            DriverStation.refreshData();
            scheduler.run();
            SimHooks.stepTiming(0.02);
        }
    }

    private void startFeeding() {
        scheduler.schedule(shot);
        run(kFeedDelaySeconds + kSettleSeconds);
        assertFeeding();
    }

    private static void assertFeeding() {
        assertTrue(spindexer.isFeeding(), "spindexer feeds");
        assertTrue(kicker.getVelocity().in(RPM) > 100.0, "kicker feeds");
    }

    private static void assertStopped(String why) {
        assertEquals(0.0, spindexer.getVelocity().in(RPM), 10.0, "spindexer, " + why);
        assertEquals(0.0, kicker.getVelocity().in(RPM), 10.0, "kicker, " + why);
    }

    @Test
    void neverFeedsUntilEverythingIsReady() {
        flywheelAtSpeed = false;
        scheduler.schedule(shot);
        run(kFeedDelaySeconds + kSettleSeconds);
        assertStopped("flywheel not at speed");
        flywheelAtSpeed = true;
        run(kSettleSeconds);
        assertFeeding();
    }

    @Test
    void turretOffTargetPausesFeedingUntilItIsBack() {
        startFeeding();
        turretDeg = 23.0;
        run(kSettleSeconds);
        assertStopped("turret off target");
        turretDeg = 20.0;
        run(kSettleSeconds);
        assertFeeding();
    }

    @Test
    void hoodOffTargetPausesFeedingUntilItIsBack() {
        startFeeding();
        hoodDeg = 7.0;
        run(kSettleSeconds);
        assertStopped("hood off target");
        hoodDeg = 10.0;
        run(kSettleSeconds);
        assertFeeding();
    }

    @Test
    void slowFlywheelPausesFeedingUntilItIsBack() {
        startFeeding();
        flywheelAtSpeed = false;
        run(kSettleSeconds);
        assertStopped("flywheel slow");
        flywheelAtSpeed = true;
        run(kSettleSeconds);
        assertFeeding();
    }

    @Test
    void endingTheShotStopsTheFeeders() {
        startFeeding();
        shot.cancel();
        run(kSettleSeconds);
        assertStopped("shot ended");
    }
}
