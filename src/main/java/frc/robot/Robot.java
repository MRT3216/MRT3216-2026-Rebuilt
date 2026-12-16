// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import static frc.robot.subsystems.shooter.ShooterConstants.kRPMFudgeRPM;

import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathfindingCommand;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.IterativeRobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.Watchdog;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.constants.Constants;
import frc.robot.constants.Constants.RobotType;
import frc.robot.util.BatteryLogger;
import frc.robot.util.CanDiagnostics;
import frc.robot.util.DemoMode;
import frc.robot.util.Elastic;
import frc.robot.util.Elastic.Notification;
import frc.robot.util.Elastic.NotificationLevel;
import frc.robot.util.HubShiftUtil;
import frc.robot.util.TuningModeSync;
import java.lang.reflect.Field;
import java.util.HashMap;
import java.util.Map;
import java.util.function.BiConsumer;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 *
 * <p>Main robot entrypoint and lifecycle manager.
 */
public class Robot extends LoggedRobot {
    public static final BatteryLogger batteryLogger = new BatteryLogger();

    private Command autonomousCommand;
    private RobotContainer robotContainer;
    // Low battery thresholds moved to Constants.RobotSafetyConstants
    private final Timer disabledTimer = new Timer();
    private final CanDiagnostics canDiagnostics = new CanDiagnostics();
    private final Alert lowBatteryAlert =
            new Alert(
                    "Battery voltage is very low, turn off the robot or replace the battery to avoid damage.",
                    AlertType.kWarning);

    /** Construct the Robot, configure logging and instantiate RobotContainer. */
    public Robot() {
        // Record metadata
        Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
        Logger.recordMetadata(
                "GitDirty",
                switch (BuildConstants.DIRTY) {
                    case 0 -> "All changes committed";
                    case 1 -> "Uncommitted changes";
                    default -> "Unknown";
                });

        // Set up data receivers & replay source
        switch (Constants.getMode()) {
            case REAL:
                // Running on a real robot, log to a USB stick ("/U/logs")
                Logger.addDataReceiver(new WPILOGWriter());
                Logger.addDataReceiver(new NT4Publisher());
                break;

            case SIM:
                // Running a physics simulator, log to NT
                Logger.addDataReceiver(new NT4Publisher());
                break;

            case REPLAY:
                // Replaying a log, set up replay source
                setUseTiming(false); // Run as fast as possible
                String logPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(logPath));
                Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
                break;
        }

        // Start AdvantageKit logger
        Logger.start();

        // Adjust loop overrun warning timeout
        try {
            Field watchdogField = IterativeRobotBase.class.getDeclaredField("m_watchdog");
            watchdogField.setAccessible(true);
            Watchdog watchdog = (Watchdog) watchdogField.get(this);
            watchdog.setTimeout(Constants.loopPeriodWatchdogSecs);
        } catch (Exception e) {
            DriverStation.reportWarning("Failed to disable loop overrun warnings.", false);
        }
        CommandScheduler.getInstance().setPeriod(Constants.loopPeriodSecs);

        // Silence joystick alerts
        DriverStation.silenceJoystickConnectionWarning(true);

        // Log active commands
        Map<String, Integer> commandCounts = new HashMap<>();
        BiConsumer<Command, Boolean> logCommandFunction =
                (Command command, Boolean active) -> {
                    String name = command.getName();
                    int count = commandCounts.getOrDefault(name, 0) + (active ? 1 : -1);
                    commandCounts.put(name, count);
                    Logger.recordOutput(
                            "CommandsUnique/" + name + "_" + Integer.toHexString(command.hashCode()), active);
                    Logger.recordOutput("CommandsAll/" + name, count > 0);
                };
        CommandScheduler.getInstance()
                .onCommandInitialize((Command command) -> logCommandFunction.accept(command, true));
        CommandScheduler.getInstance()
                .onCommandFinish((Command command) -> logCommandFunction.accept(command, false));
        CommandScheduler.getInstance()
                .onCommandInterrupt((Command command) -> logCommandFunction.accept(command, false));

        // Configure Driver Station for sim
        RoboRioSim.setTeamNumber(3216);
        if (Constants.robot == RobotType.SIMBOT) {
            DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
            DriverStationSim.notifyNewData();
        }

        // Reset alert timers
        disabledTimer.restart();

        // Instantiate our RobotContainer. This will perform all our button bindings,
        // and put our autonomous chooser on the dashboard.
        robotContainer = new RobotContainer();

        // ── PathPlanner Java warmup ──────────────────────────────────────────
        // The first execution of FollowPathCommand / PathfindingCommand is slow
        // because the JVM must class-load and JIT-compile all the trajectory
        // generation code.  Running the official warmup commands during disabled
        // pre-pays that cost so autonomous doesn't see a loop overrun on the first
        // path segment.  Both commands already call .ignoringDisable(true).
        CommandScheduler.getInstance()
                .schedule(
                        FollowPathCommand.warmupCommand(), // .ignoringDisable(true) built-in
                        PathfindingCommand.warmupCommand()); // .ignoringDisable(true) built-in
    }

    /** This function is called periodically during all modes. */
    @Override
    public void robotPeriodic() {
        // Sync tuningMode with NetworkTables for dashboard control
        TuningModeSync.periodic();
        // Optionally switch the thread to high priority to improve loop
        // timing (see the template project documentation for details)
        // Threads.setCurrentThreadPriority(true, 99);

        // ── BatteryLogger (pre-scheduler) ────────────────────────────────────
        // Set battery voltage BEFORE CommandScheduler.run() so that subsystem
        // periodic() calls to reportCurrentUsage() use the current loop's voltage
        // for power/energy calculations, not the previous loop's stale value.
        batteryLogger.setBatteryVoltage(RobotController.getBatteryVoltage());
        batteryLogger.setRioCurrent(RobotController.getInputCurrent());

        // Runs the Scheduler. This is responsible for polling buttons, adding
        // newly-scheduled commands, running already-scheduled commands, removing
        // finished or interrupted commands, and running subsystem periodic() methods.
        // This must be called from the robot's periodic block in order for anything in
        // the Command-based framework to work.
        CommandScheduler.getInstance().run();

        // ── BatteryLogger (post-scheduler) ────────────────────────────────────
        // Subsystems have now reported their current draws via reportCurrentUsage().
        // Aggregate fixed device draws and publish cumulative energy telemetry.
        batteryLogger.periodicAfterScheduler();

        // CAN bus and power-rail health (logging and alerts only).
        canDiagnostics.periodic();
        DemoMode.periodic();

        // ── HubShift telemetry ────────────────────────────────────────────────
        // Official shift — for logging/replay only.
        var officialShift = HubShiftUtil.getOfficialShiftInfo();
        Logger.recordOutput("HubShift/CurrentShift", officialShift.currentShift().name());
        Logger.recordOutput("HubShift/Active", officialShift.active());
        Logger.recordOutput("HubShift/ElapsedTime", officialShift.elapsedTime());
        Logger.recordOutput("HubShift/RemainingTime", officialShift.remainingTime());

        // Shifted shift — all co-pilot dashboard widgets use these keys.
        var shiftedShift = HubShiftUtil.getShiftedShiftInfo();
        Logger.recordOutput("HubShift/ShiftedActive", shiftedShift.active());
        Logger.recordOutput("HubShift/ShiftedRemainingTime", shiftedShift.remainingTime());
        Logger.recordOutput("HubShift/ShiftedCurrentShift", shiftedShift.currentShift().name());

        // Whether our alliance is active first (SHIFT1). Shown as "Active First?" on dashboard.
        Logger.recordOutput(
                "HubShift/ActiveFirst",
                HubShiftUtil.getFirstActiveAlliance()
                        == DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue));
        Logger.recordOutput("MatchTime", DriverStation.getMatchTime());

        // RPM fudge — logged every cycle so the dashboard display is always current
        // even when no shoot command is active.
        Logger.recordOutput("ShooterTelemetry/rpmFudgeRPM", kRPMFudgeRPM.get());

        // Battery voltage — published every loop for Elastic dashboard widgets.
        // RobotController.getBatteryVoltage() is already cached by the HAL each loop.
        Logger.recordOutput("Battery/Voltage", RobotController.getBatteryVoltage());

        if (RobotController.getBatteryVoltage() > 0.0
                && RobotController.getBatteryVoltage() <= Constants.RobotSafetyConstants.kLowBatteryVoltage
                && disabledTimer.hasElapsed(Constants.RobotSafetyConstants.kLowBatteryDisabledSecs)) {
            lowBatteryAlert.set(true);
        }

        // Return to non-RT thread priority (do not modify the first argument)
        // Threads.setCurrentThreadPriority(false, 10);
    }

    /** This function is called once when the robot is disabled. */
    @Override
    public void disabledInit() {
        disabledTimer.restart();
        // Demo safety: the shooter must be re-armed after every disable.
        DemoMode.onDisable();
        Elastic.selectTab("Disabled");
    }

    /** This function is called periodically when disabled. */
    @Override
    public void disabledPeriodic() {}

    /** This autonomous runs the autonomous command selected by your {@link RobotContainer} class. */
    @Override
    public void autonomousInit() {
        Elastic.selectTab("Auto");
        autonomousCommand = robotContainer.getAutonomousCommand();

        // Schedule the selected auto command.  teleopInit() will cancel it.
        if (autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(autonomousCommand);
        }
    }

    /** This function is called periodically during autonomous. */
    @Override
    public void autonomousPeriodic() {}

    /** This function is called once when teleop is enabled. */
    @Override
    public void teleopInit() {
        // This makes sure that the autonomous stops running when
        // teleop starts running. If you want the autonomous to
        // continue until interrupted by another command, remove
        // this line or comment it out.
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
        }
        HubShiftUtil.initialize();
        Elastic.selectTab("Teleop");
        Elastic.sendNotification(
                new Notification(
                        NotificationLevel.INFO, "Teleop Started", "Hub shift timer running.", 3000));
    }

    /** This function is called periodically during operator control. */
    @Override
    public void teleopPeriodic() {}

    /** This function is called once when test mode is enabled. */
    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    /** This function is called periodically during test mode. */
    @Override
    public void testPeriodic() {}

    /** This function is called once when the robot is first started up. */
    @Override
    public void simulationInit() {
        // Ensure the simulator starts on Blue1 by default. This runs when the
        // simulation session begins which avoids UI/initialization ordering issues.
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        DriverStationSim.notifyNewData();
    }

    /** This function is called periodically whilst in simulation. */
    @Override
    public void simulationPeriodic() {}
}
