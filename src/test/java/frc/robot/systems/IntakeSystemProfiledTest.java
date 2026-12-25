package frc.robot.systems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Volts;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimDeviceSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.constants.RobotMap;
import frc.robot.subsystems.intake.IntakePivotSubsystem;
import frc.robot.subsystems.intake.IntakeRollersSubsystem;
import frc.robot.systems.IntakeSystem.IntakeStates;
import java.lang.reflect.Field;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Runs the real profiled intake commands on the simulated arm. A blocked arm is one whose physics
 * is not stepped, so it stays put whatever the motor does.
 */
class IntakeSystemProfiledTest {
    private static final String kSpark = "SPARK Flex [" + RobotMap.Intake.Pivot.kLeftMotorId + "]";
    private static final CommandScheduler scheduler = CommandScheduler.getInstance();
    private static IntakePivotSubsystem pivot;
    private static RecordingRollers rollers;

    /** Records which way the rollers were told to turn: 1 in, -1 out, 0 not running. */
    private static final class RecordingRollers extends IntakeRollersSubsystem {
        int direction = 0;

        @Override
        public Command intakeBalls() {
            return startEnd(() -> direction = 1, () -> direction = 0);
        }

        @Override
        public Command ejectBalls() {
            return startEnd(() -> direction = -1, () -> direction = 0);
        }
    }

    private IntakeSystem intake;
    private boolean armBlocked;
    private boolean feeding;

    @BeforeAll
    static void create() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        pivot = new IntakePivotSubsystem();
        rollers = new RecordingRollers();
        // Stepped by hand below, so a test can hold the arm still.
        scheduler.unregisterSubsystem(pivot, rollers);
    }

    @AfterAll
    static void resume() {
        SimHooks.resumeTiming();
    }

    @BeforeEach
    void setUp() {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        scheduler.cancelAll();
        scheduler.getDefaultButtonLoop().clear();
        intake = new IntakeSystem(rollers, pivot);
        armBlocked = false;
        feeding = false;
        zeroSimulatedEncoder();
        // Start every test with the arm up.
        Command raise = pivot.profiledHold(Degrees.of(80));
        scheduler.schedule(raise);
        run(2.0);
        scheduler.cancelAll();
        assertEquals(80.0, degrees(), 5.0);
    }

    @AfterEach
    void tearDown() {
        scheduler.cancelAll();
        scheduler.getDefaultButtonLoop().clear();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
    }

    /** The simulated encoder slips when the arm hits a stop, so line it up again between tests. */
    private void zeroSimulatedEncoder() {
        Command push = pivot.setVoltage(Volts.of(-1));
        scheduler.schedule(push);
        run(1.5);
        push.cancel();
        setSimulatedEncoder(0.0);
        run(0.04);
    }

    private static void setSimulatedEncoder(double degrees) {
        new SimDeviceSim(kSpark).getDouble("Position").set(degrees / 360.0);
        new SimDeviceSim(kSpark + " RELATIVE ENCODER").getDouble("Position").set(degrees / 360.0);
    }

    /** Last voltage sent to the arm motor. */
    private static double commandedVolts() {
        return new SimDeviceSim(kSpark).getDouble("Setpoint").get();
    }

    private static double degrees() {
        return pivot.getAngle().in(Degrees);
    }

    /** Arm at the deploy stop; the simulated encoder slips a few degrees when the arm hits it. */
    private static void assertDown() {
        assertEquals(0.0, degrees(), 8.0);
    }

    private void run(double seconds) {
        for (int i = 0; i < Math.round(seconds / 0.02); i++) {
            DriverStationSim.notifyNewData();
            DriverStation.refreshData();
            pivot.periodic();
            if (!armBlocked) {
                pivot.simulationPeriodic();
            }
            scheduler.run();
            SimHooks.stepTiming(0.02);
        }
    }

    private void deploy() {
        scheduler.schedule(intake.profiledDeploy());
        run(1.5);
        assertDown();
        assertEquals(IntakeStates.Deployed, intake.getState());
    }

    @Test
    void deployReachesTheStopAndRecordsIt() {
        Command deploy = intake.profiledDeploy();
        scheduler.schedule(deploy);
        run(1.5);
        assertFalse(deploy.isScheduled());
        assertDown();
        assertEquals(IntakeStates.Deployed, intake.getState());
    }

    @Test
    void blockedDeployGivesUpAndStopsPushing() {
        armBlocked = true;
        Command deploy = intake.profiledDeploy();
        scheduler.schedule(deploy);
        double hardestPush = 0.0;
        for (int i = 0; i < 95; i++) { // 1.9 s
            run(0.02);
            hardestPush = Math.min(hardestPush, commandedVolts());
        }
        assertTrue(hardestPush < -1.0, "hardest push " + hardestPush);
        assertTrue(deploy.isScheduled());
        run(0.2);
        assertFalse(deploy.isScheduled());
        assertEquals(0.0, commandedVolts(), 1e-9);
        assertEquals(IntakeStates.Stowed, intake.getState());
    }

    @Test
    void stowBlockedAtTheBottomIsStillDeployed() {
        deploy();
        armBlocked = true;
        Command stow = intake.profiledStow();
        scheduler.schedule(stow);
        run(1.9);
        assertTrue(commandedVolts() > 0.1, "sent " + commandedVolts());
        run(0.2);
        assertFalse(stow.isScheduled());
        assertEquals(0.0, commandedVolts(), 1e-9);
        assertEquals(IntakeStates.Deployed, intake.getState());
    }

    @Test
    void armRestingTwoDegreesAboveTheDeployStopCountsAsDeployed() {
        armBlocked = true;
        setSimulatedEncoder(2.0);
        run(0.02);
        scheduler.schedule(intake.profiledDeploy());
        run(0.1);
        assertEquals(IntakeStates.Deployed, intake.getState());
    }

    @Test
    void anArmWithoutATrustedPositionIsNeverDeployed() throws Exception {
        armBlocked = true;
        setSimulatedEncoder(0.0);
        run(0.02);
        Field trusted = IntakePivotSubsystem.class.getDeclaredField("positionTrusted");
        trusted.setAccessible(true);
        trusted.setBoolean(pivot, false);
        try {
            scheduler.schedule(intake.profiledDeploy());
            run(2.2);
            assertEquals(IntakeStates.Stowed, intake.getState());
        } finally {
            trusted.setBoolean(pivot, true);
        }
    }

    @Test
    void armReadingPastTheDeployStopStartsTheRollersAtOnce() {
        armBlocked = true;
        setSimulatedEncoder(-4.0);
        run(0.02);
        scheduler.schedule(intake.profiledIntake());
        run(0.1);
        assertEquals(1, rollers.direction);
        assertEquals(IntakeStates.Deployed, intake.getState());
    }

    @Test
    void armTwoDegreesShortOfStowedIsNotStowedYet() {
        deploy();
        armBlocked = true;
        setSimulatedEncoder(123.0);
        run(0.02);
        Command stow = intake.profiledStow();
        scheduler.schedule(stow);
        run(0.1);
        assertTrue(stow.isScheduled());
    }

    @Test
    void intakeDeploysAgainAfterAStowThatStoppedHalfway() {
        deploy();
        Command stow = intake.profiledStow();
        scheduler.schedule(stow);
        run(0.3);
        armBlocked = true;
        run(1.8);
        assertTrue(degrees() > 15.0, "arm at " + degrees());
        assertFalse(stow.isScheduled());
        assertIntakePressDeploysFirst();
    }

    @Test
    void intakeDeploysAgainAfterAStowThatWasInterrupted() {
        deploy();
        Command stow = intake.profiledStow();
        scheduler.schedule(stow);
        run(0.3);
        assertTrue(degrees() > 15.0, "arm at " + degrees());
        stow.cancel();
        assertIntakePressDeploysFirst();
    }

    private void assertIntakePressDeploysFirst() {
        armBlocked = false;
        scheduler.schedule(intake.profiledIntake());
        run(0.06);
        assertEquals(0, rollers.direction);
        run(1.5);
        assertDown();
        assertEquals(1, rollers.direction);
        assertEquals(IntakeStates.Deployed, intake.getState());
    }

    @Test
    void feedingWithTheArmStowedDoesNotStartALift() {
        intake.bindAutomaticFeedSweep(() -> feeding);
        run(0.1);
        feeding = true;
        run(0.1);
        assertNull(pivot.getCurrentCommand());
    }

    @Test
    void intakeRunsTheRollersAfterABlockedDeployAndTheNextPressTriesAgain() {
        armBlocked = true;
        Command held = intake.profiledIntake();
        scheduler.schedule(held);
        run(1.9);
        assertEquals(0, rollers.direction);
        run(0.2);
        assertEquals(1, rollers.direction);
        held.cancel();

        armBlocked = false;
        scheduler.schedule(intake.profiledIntake());
        run(1.5);
        assertDown();
        assertEquals(IntakeStates.Deployed, intake.getState());
    }

    @Test
    void ejectDeploysThenRunsTheRollersBackwards() {
        scheduler.schedule(intake.profiledEject());
        run(0.1);
        assertEquals(0, rollers.direction);
        run(1.4);
        assertDown();
        assertEquals(-1, rollers.direction);
    }

    @Test
    void armLiftsByItselfOnlyOnceBallsFeed() {
        intake.bindAutomaticFeedSweep(() -> feeding);
        deploy();
        run(0.5);
        assertDown();
        feeding = true;
        run(2.0);
        assertTrue(degrees() > 40.0, "arm at " + degrees());
        assertEquals(IntakeStates.Stowed, intake.getState());
        run(0.4);
        assertTrue(pivot.getCurrentCommand() != null); // a free arm is never taken for a blocked one
    }

    @Test
    void liftAFewDegreesBehindIsNotTakenForBlocked() {
        deploy();
        armBlocked = true;
        feeding = true;
        scheduler.schedule(intake.feedSweep(() -> feeding));
        run(0.12); // the goal moves 3.75 deg, then waits there
        feeding = false;
        run(3.0);
        assertTrue(commandedVolts() > 0.3, "sent " + commandedVolts());
        assertTrue(pivot.getCurrentCommand() != null);
    }

    @Test
    void blockedLiftGivesUpAndStopsPushingWhileStillFeeding() {
        intake.bindAutomaticFeedSweep(() -> feeding);
        deploy();
        armBlocked = true;
        feeding = true;
        double hardestPush = 0.0;
        for (int i = 0; i < 100; i++) { // 2 s; the goal leaves the arm behind after about 0.2 s
            run(0.02);
            hardestPush = Math.max(hardestPush, commandedVolts());
        }
        assertTrue(hardestPush > 1.0, "hardest push " + hardestPush);
        assertTrue(pivot.getCurrentCommand() != null);
        run(0.5);
        for (int i = 0; i < 50; i++) {
            run(0.02);
            assertNull(pivot.getCurrentCommand());
            assertEquals(0.0, commandedVolts(), 1e-9);
        }

        // The next lift gets its full time again.
        armBlocked = false;
        scheduler.schedule(intake.feedSweep(() -> true));
        run(2.0);
        assertTrue(degrees() > 40.0, "arm at " + degrees());
    }

    @Test
    void holdingIntakeKeepsTheArmDownUntilLetGo() {
        assertArmStaysDownWhileHeld(intake.profiledIntake());
    }

    @Test
    void holdingEjectKeepsTheArmDownUntilLetGo() {
        assertArmStaysDownWhileHeld(intake.profiledEject());
    }

    @Test
    void feedingThatStartsDuringAHoldLiftsTheArmOnlyAfterLetGo() {
        intake.bindAutomaticFeedSweep(() -> feeding);
        deploy();
        Command held = intake.profiledIntake();
        scheduler.schedule(held);
        run(0.2);
        feeding = true;
        run(1.0);
        assertDown();
        assertTrue(held.isScheduled());
        held.cancel();
        run(2.0);
        assertTrue(degrees() > 40.0, "arm at " + degrees());
    }

    @Test
    void liftWaitsWhileFeedingPauses() {
        intake.bindAutomaticFeedSweep(() -> feeding);
        deploy();
        feeding = true;
        run(1.0);
        feeding = false;
        run(0.5);
        double paused = degrees();
        run(1.0);
        assertEquals(paused, degrees(), 2.0);
        feeding = true;
        run(1.0);
        assertTrue(degrees() > paused + 15.0, "arm at " + degrees() + ", paused at " + paused);
    }

    private void assertArmStaysDownWhileHeld(Command held) {
        intake.bindAutomaticFeedSweep(() -> feeding);
        deploy();
        feeding = true;
        run(2.0);
        assertTrue(degrees() > 40.0, "arm at " + degrees());

        // Pressing the button during the lift brings the arm down, and it stays down.
        scheduler.schedule(held);
        run(1.5);
        for (int i = 0; i < 10; i++) {
            run(0.2);
            assertDown();
        }
        assertTrue(held.isScheduled());
        assertTrue(rollers.direction != 0);

        held.cancel();
        run(2.0);
        assertTrue(degrees() > 40.0, "arm at " + degrees());
    }
}
