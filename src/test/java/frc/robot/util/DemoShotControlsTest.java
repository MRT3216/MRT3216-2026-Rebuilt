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

/** Drives the shot-button rules with a simulated controller and fake shot commands. */
class DemoShotControlsTest {
    private static final int PORT = 3;

    private static class Fake {
        int starts = 0;
        int ends = 0;
        final Command command;

        Fake(Subsystem requirement) {
            command = Commands.startEnd(() -> starts++, () -> ends++, requirement).withName("fake");
        }

        boolean running() {
            return starts > ends;
        }
    }

    private XboxControllerSim sim;
    private boolean canShoot;
    private boolean hasTarget;
    private boolean manualAllowed;
    private boolean manualLive;
    private boolean presetButton;
    private int manualStartCalls;
    private int armToggles;
    private Fake tagShot;
    private Fake tagAim;
    private Fake manualShot;
    private DemoShotControls controls;

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize(500, 0));
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        assertTrue(DriverStation.isEnabled());
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().getDefaultButtonLoop().clear();

        sim = new XboxControllerSim(PORT);
        // Simulated joystick state outlives a test: release everything the last test left held.
        sim.setRightTriggerAxis(0.0);
        sim.setLeftTriggerAxis(0.0);
        sim.setRightBumperButton(false);
        sim.setRightStickButton(false);
        sim.setPOV(-1);
        sim.setBButton(false);
        sim.setBackButton(false);
        sim.notifyNewData();
        DriverStation.refreshData();
        var pad = new CommandXboxController(PORT);
        canShoot = true;
        hasTarget = true;
        manualAllowed = true;
        manualLive = true;
        presetButton = false;
        manualStartCalls = 0;
        armToggles = 0;
        // All three shot commands share one subsystem, like the real shooter commands do.
        Subsystem shooter = new SubsystemBase() {};
        tagShot = new Fake(shooter);
        tagAim = new Fake(shooter);
        manualShot = new Fake(shooter);
        controls =
                new DemoShotControls(
                        pad.back(),
                        pad.b(),
                        pad.rightTrigger(),
                        pad.leftTrigger(),
                        pad.rightBumper(),
                        () -> canShoot,
                        () -> hasTarget,
                        () -> armToggles++,
                        tagShot.command,
                        tagAim.command,
                        () -> presetButton || DemoShotControls.presetInputs(pad).getAsBoolean(),
                        () -> {
                            manualStartCalls++;
                            return manualAllowed;
                        },
                        () -> manualLive,
                        manualShot.command);
        step();
    }

    @AfterEach
    void tearDown() {
        sim.setRightTriggerAxis(0.0);
        sim.setLeftTriggerAxis(0.0);
        sim.setRightBumperButton(false);
        sim.setRightStickButton(false);
        sim.setPOV(-1);
        sim.setBButton(false);
        sim.setBackButton(false);
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().getDefaultButtonLoop().clear();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    private void step() {
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        CommandScheduler.getInstance().run();
    }

    private void rt(boolean down) {
        sim.setRightTriggerAxis(down ? 1.0 : 0.0);
        step();
    }

    private void lt(boolean down) {
        sim.setLeftTriggerAxis(down ? 1.0 : 0.0);
        step();
    }

    private void rb(boolean down) {
        sim.setRightBumperButton(down);
        step();
    }

    private void b(boolean down) {
        sim.setBButton(down);
        step();
    }

    private void back(boolean down) {
        sim.setBackButton(down);
        step();
    }

    @Test
    void rtPressWithPermissionAndTagStartsTheTagShotAndReleaseStopsIt() {
        rt(true);
        assertTrue(tagShot.running());
        assertTrue(controls.isTagShotRunning());
        rt(false);
        assertFalse(tagShot.running());
        assertFalse(controls.isTagShotRunning());
    }

    @Test
    void rtPressWithoutATagDoesNotShootAndATagAppearingLaterDoesNotStartIt() {
        hasTarget = false;
        rt(true);
        assertEquals(0, tagShot.starts);
        hasTarget = true;
        step();
        assertEquals(0, tagShot.starts);
    }

    @Test
    void rtPressWhileDisarmedDoesNotShootAndArmingLaterDoesNotStartIt() {
        canShoot = false;
        rt(true);
        assertEquals(0, tagShot.starts);
        canShoot = true;
        step();
        assertEquals(0, tagShot.starts);
    }

    @Test
    void disarmingEndsARunningTagShot() {
        rt(true);
        assertTrue(tagShot.running());
        canShoot = false;
        step();
        assertFalse(tagShot.running());
        assertFalse(controls.isTagShotRunning());
    }

    @Test
    void bHeldBlocksShotsAndEndsRunningOnes() {
        rt(true);
        assertTrue(tagShot.running());
        b(true);
        assertFalse(tagShot.running());
        // releasing B with RT still held does not restart it
        b(false);
        assertEquals(1, tagShot.starts);
    }

    @Test
    void rbStartsManualShotOnPressWithoutNeedingATag() {
        hasTarget = false;
        rb(true);
        assertTrue(manualShot.running());
        assertTrue(controls.isManualShotRunning());
        rb(false);
        assertFalse(manualShot.running());
        assertFalse(controls.isManualShotRunning());
    }

    @Test
    void rbHeldWhileDisarmedStaysOffWhenArmedLater() {
        canShoot = false;
        rb(true);
        assertEquals(0, manualShot.starts);
        canShoot = true;
        step();
        assertEquals(0, manualShot.starts);
    }

    @Test
    void releasingBWithRbStillHeldDoesNotStartAShot() {
        b(true);
        rb(true);
        assertEquals(0, manualShot.starts);
        b(false);
        assertEquals(0, manualShot.starts);
    }

    @Test
    void backCannotArmWhileBIsHeld() {
        b(true);
        back(true);
        assertEquals(0, armToggles);
        back(false);
        b(false);
        back(true);
        assertEquals(1, armToggles);
    }

    @Test
    void ltAimsOnlyWithATagAndYieldsToRt() {
        lt(true);
        assertTrue(tagAim.running());
        rt(true);
        assertFalse(tagAim.running());
        assertTrue(tagShot.running());
        rt(false);
        step(); // triggers are polled before commands end, so aim resumes one loop later
        assertTrue(tagAim.running()); // LT still held: aim resumes
    }

    @Test
    void ltDoesNothingWithoutATagOrWhileBIsHeld() {
        hasTarget = false;
        lt(true);
        assertEquals(0, tagAim.starts);
        lt(false);
        hasTarget = true;
        b(true);
        lt(true);
        assertEquals(0, tagAim.starts);
    }

    @Test
    void losingTheTagEndsARunningTagShotAndRegainingItDoesNotRestartIt() {
        rt(true);
        assertTrue(tagShot.running());
        hasTarget = false;
        step();
        assertFalse(tagShot.running());
        hasTarget = true;
        step();
        assertEquals(1, tagShot.starts); // RT is still held, but a new press is needed
    }

    @Test
    void releasingBWhileBackIsHeldDoesNotArm() {
        b(true);
        back(true);
        assertEquals(0, armToggles);
        b(false);
        assertEquals(0, armToggles);
    }

    @Test
    void aRefusedRtPressDuringAManualShotDoesNotCancelItOrStartATagShotLater() {
        rb(true);
        assertTrue(manualShot.running());
        rt(true); // valid tag and permission: refused only because a manual shot is running
        assertTrue(manualShot.running());
        assertEquals(0, tagShot.starts);
        rb(false);
        assertFalse(manualShot.running());
        step();
        assertEquals(0, tagShot.starts); // RT is still held, but there was no fresh press
    }

    @Test
    void anRtPressWithoutATagDoesNotCancelARunningManualShot() {
        rb(true);
        hasTarget = false;
        rt(true);
        assertTrue(manualShot.running());
        assertEquals(0, tagShot.starts);
    }

    @Test
    void aTagShotDoesNoWorkOnTheCycleThatDetectsTagLoss() {
        rt(true);
        assertTrue(tagShot.running());
        hasTarget = false;
        step();
        assertFalse(tagShot.running());
        assertFalse(controls.isAimActive());
    }

    @Test
    void drivetrainAimFollowsTheRunningShotNotTheRawButtons() {
        assertFalse(controls.isAimActive());
        rb(true);
        lt(true); // LT during a manual shot: no aim
        assertFalse(controls.isAimActive());
        rt(true); // refused RT: no aim
        assertFalse(controls.isAimActive());
        rb(false);
        rt(false);
        step();
        assertTrue(controls.isAimActive()); // LT still held, no shot: aim resumes
        rt(true);
        assertTrue(controls.isAimActive()); // tag shot running
        hasTarget = false;
        step();
        assertFalse(controls.isAimActive()); // tag lost: no steering toward a fallback
    }

    @Test
    void anRtPressWhileBIsHeldDoesNotShoot() {
        b(true);
        rt(true);
        assertEquals(0, tagShot.starts);
    }

    @Test
    void ltDoesNotInterruptAManualShotAndAimResumesAfterwards() {
        rb(true);
        assertTrue(manualShot.running());
        lt(true);
        assertTrue(manualShot.running());
        assertEquals(0, tagAim.starts);
        rb(false);
        assertFalse(manualShot.running());
        step();
        assertTrue(tagAim.running()); // LT still held
    }

    @Test
    void aManualShotPressDuringATagShotIsRefused() {
        rt(true);
        assertTrue(tagShot.running());
        rb(true);
        assertTrue(tagShot.running());
        assertEquals(0, manualShot.starts);
    }

    @Test
    void refusedManualShotNeverInterruptsRunningAim() {
        lt(true);
        assertTrue(tagAim.running());
        manualAllowed = false;
        sim.setRightBumperButton(true);
        step();
        assertFalse(manualShot.running());
        assertEquals(0, manualShot.starts);
        assertTrue(tagAim.running());
        sim.setRightBumperButton(false);
        step();
    }

    @Test
    void manualShotEndsWhenItStopsBeingAllowed() {
        sim.setRightBumperButton(true);
        step();
        assertTrue(manualShot.running());
        manualLive = false;
        step();
        assertFalse(manualShot.running());
        sim.setRightBumperButton(false);
        step();
    }

    @Test
    void enablingManualShotWhileRbIsHeldDoesNotStartIt() {
        manualAllowed = false;
        sim.setRightBumperButton(true);
        step();
        assertEquals(0, manualShot.starts);
        manualAllowed = true;
        step();
        step();
        assertEquals(0, manualShot.starts);
        // A fresh press starts it.
        sim.setRightBumperButton(false);
        step();
        sim.setRightBumperButton(true);
        step();
        assertEquals(1, manualShot.starts);
        sim.setRightBumperButton(false);
        step();
    }

    @Test
    void presetIsValidatedAndSnapshotOncePerAcceptedPress() {
        sim.setRightBumperButton(true);
        step();
        step();
        step();
        assertEquals(1, manualStartCalls);
        assertEquals(1, manualShot.starts);
        sim.setRightBumperButton(false);
        step();
    }

    @Test
    void refusedPressesDoNotTakeASnapshot() {
        canShoot = false;
        sim.setRightBumperButton(true);
        step();
        assertEquals(0, manualStartCalls);
        sim.setRightBumperButton(false);
        step();
        canShoot = true;
        sim.setRightTriggerAxis(1.0);
        step();
        assertTrue(tagShot.running());
        sim.setRightBumperButton(true);
        step();
        assertEquals(0, manualStartCalls);
        sim.setRightBumperButton(false);
        sim.setRightTriggerAxis(0.0);
        step();
    }

    @Test
    void changingThePresetDuringAShotDoesNotEndIt() {
        sim.setRightBumperButton(true);
        step();
        assertTrue(manualShot.running());
        // The selected preset becomes unusable; the snapshot check is not repeated while running.
        manualAllowed = false;
        step();
        step();
        assertTrue(manualShot.running());
        assertEquals(1, manualStartCalls);
        sim.setRightBumperButton(false);
        step();
    }

    @Test
    void rbPressedWithAPresetButtonInTheSameUpdateStartsNothing() {
        presetButton = true;
        sim.setRightBumperButton(true);
        step();
        assertEquals(0, manualStartCalls);
        assertEquals(0, manualShot.starts);
        // Releasing the D-pad while RB stays held does not start a shot (needs a fresh press).
        presetButton = false;
        step();
        step();
        assertEquals(0, manualShot.starts);
        sim.setRightBumperButton(false);
        step();
        sim.setRightBumperButton(true);
        step();
        assertEquals(1, manualShot.starts);
        sim.setRightBumperButton(false);
        step();
    }

    @Test
    void rbPressedWithTheRightStickClickInTheSameUpdateStartsNothing() {
        sim.setRightStickButton(true);
        sim.setRightBumperButton(true);
        step();
        assertEquals(0, manualStartCalls);
        assertEquals(0, manualShot.starts);
        sim.setRightStickButton(false);
        sim.setRightBumperButton(false);
        step();
        // A plain RB press still starts the shot.
        sim.setRightBumperButton(true);
        step();
        assertEquals(1, manualShot.starts);
        sim.setRightBumperButton(false);
        step();
    }

    @Test
    void rbPressedWithAnyDpadDirectionInTheSameUpdateStartsNothing() {
        for (int pov : new int[] {0, 90, 180, 270}) {
            sim.setPOV(pov);
            sim.setRightBumperButton(true);
            step();
            assertEquals(0, manualStartCalls, "pov " + pov);
            assertEquals(0, manualShot.starts, "pov " + pov);
            sim.setPOV(-1);
            sim.setRightBumperButton(false);
            step();
        }
    }
}
