package frc.robot.util;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.RobotController;
import frc.robot.generated.TunerConstants;
import org.littletonrobotics.junction.Logger;

/**
 * Logs CAN bus health every loop so a bad wire (short, loose connector, termination fault) shows up
 * in the log and on the dashboard instead of as "the robot randomly dies".
 *
 * <p>What a failing bus looks like in the log: {@code BusOffCount} or the error counters climbing
 * while driving, {@code Utilization} pinned near 100%, several devices disconnecting at the same
 * timestamp, or {@code BrownedOut} going true without a battery sag. Logging only; this class never
 * commands hardware.
 */
public final class CanDiagnostics {
    private static final double kHighUtilizationPercent = 90.0;
    private static final int kLogEveryNLoops = 5; // 10 Hz at the 50 Hz loop

    private final Alert rioBusOffAlert =
            new Alert("roboRIO CAN bus went bus-off. Check CAN wiring.", AlertType.kError);
    private final Alert rioErrorsAlert =
            new Alert("roboRIO CAN bus errors are increasing. Check CAN wiring.", AlertType.kWarning);
    private final Alert canivoreBusOffAlert =
            new Alert("CANivore CAN bus went bus-off. Check CAN wiring.", AlertType.kError);
    private final Alert canivoreErrorsAlert =
            new Alert("CANivore CAN bus errors are increasing. Check CAN wiring.", AlertType.kWarning);
    private final Alert highUtilizationAlert =
            new Alert("CAN bus utilization above 90%.", AlertType.kWarning);
    private final Alert brownoutAlert =
            new Alert("roboRIO browned out this session. Check battery and wiring.", AlertType.kError);

    private int loopCount = 0;
    private int rioBusOffBaseline = -1;
    private int rioErrorBaseline = -1;
    private int canivoreBusOffBaseline = -1;
    private int canivoreErrorBaseline = -1;
    private boolean brownedOutSeen = false;

    /** Call once per loop from {@code Robot.robotPeriodic()}. */
    public void periodic() {
        brownedOutSeen |= RobotController.isBrownedOut();
        brownoutAlert.set(brownedOutSeen);

        if (loopCount++ % kLogEveryNLoops != 0) return;

        // roboRIO CAN bus.
        var rio = RobotController.getCANStatus();
        int rioErrors = rio.receiveErrorCount + rio.transmitErrorCount;
        if (rioBusOffBaseline < 0) {
            rioBusOffBaseline = rio.busOffCount;
            rioErrorBaseline = rioErrors;
        }
        Logger.recordOutput("CAN/Rio/Utilization", rio.percentBusUtilization * 100.0);
        Logger.recordOutput("CAN/Rio/BusOffCount", rio.busOffCount);
        Logger.recordOutput("CAN/Rio/TxFullCount", rio.txFullCount);
        Logger.recordOutput("CAN/Rio/ReceiveErrorCount", rio.receiveErrorCount);
        Logger.recordOutput("CAN/Rio/TransmitErrorCount", rio.transmitErrorCount);
        rioBusOffAlert.set(rio.busOffCount > rioBusOffBaseline);
        rioErrorsAlert.set(rioErrors > rioErrorBaseline + 10);

        // CANivore / CAN FD bus used by the drivetrain.
        var canivore = TunerConstants.kCANBus.getStatus();
        int canivoreErrors = canivore.REC + canivore.TEC;
        if (canivoreBusOffBaseline < 0) {
            canivoreBusOffBaseline = canivore.BusOffCount;
            canivoreErrorBaseline = canivoreErrors;
        }
        Logger.recordOutput("CAN/Canivore/Utilization", (double) canivore.BusUtilization * 100.0);
        Logger.recordOutput("CAN/Canivore/BusOffCount", canivore.BusOffCount);
        Logger.recordOutput("CAN/Canivore/TxFullCount", canivore.TxFullCount);
        Logger.recordOutput("CAN/Canivore/ReceiveErrorCount", canivore.REC);
        Logger.recordOutput("CAN/Canivore/TransmitErrorCount", canivore.TEC);
        Logger.recordOutput("CAN/Canivore/Status", canivore.Status.getName());
        canivoreBusOffAlert.set(canivore.BusOffCount > canivoreBusOffBaseline);
        canivoreErrorsAlert.set(canivoreErrors > canivoreErrorBaseline + 10);

        highUtilizationAlert.set(
                rio.percentBusUtilization * 100.0 > kHighUtilizationPercent
                        || canivore.BusUtilization * 100.0 > kHighUtilizationPercent);

        // Power rails: a short often shows up here before anything else.
        Logger.recordOutput("Power/BrownedOut", RobotController.isBrownedOut());
        Logger.recordOutput("Power/BrownedOutSeen", brownedOutSeen);
        Logger.recordOutput("Power/Faults3V3", RobotController.getFaultCount3V3());
        Logger.recordOutput("Power/Faults5V", RobotController.getFaultCount5V());
        Logger.recordOutput("Power/Faults6V", RobotController.getFaultCount6V());
        Logger.recordOutput("Power/RioInputCurrentAmps", RobotController.getInputCurrent());
    }
}
