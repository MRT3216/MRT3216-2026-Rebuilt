package frc.robot.subsystems.lights;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.Constants;
import frc.robot.constants.Constants.LEDsConstants;
import frc.robot.constants.RobotMap.LEDs;
import java.util.function.BooleanSupplier;
import java.util.function.IntSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

/**
 * LED subsystem: drives the addressable strip from robot state. Effects are drawn into a {@link
 * LedFrame} by {@link DemoLedRenderer} and written here with gamma 2.2 applied to every color.
 *
 * <p>Priority (highest first): tuning mode (off), disabled attract mode (wave, sparkle, rainbow
 * sweeps), autonomous wave, defence-mode chase, the demo pattern (with the speed-mode bar), then
 * the attract look when no demo pattern supplier is set.
 */
public class LEDSubsystem extends SubsystemBase {
    // region Hardware

    private final AddressableLED led;
    private final AddressableLEDBuffer ledBuffer;

    private LoggedMechanism2d ledSim;
    private LoggedMechanismLigament2d[] ledLigaments;

    // endregion

    // region State

    private Color allianceColor = Color.kCyan;

    /** Flags set by external commands to override the default shift-based pattern. */
    private boolean intaking = false;

    private boolean aimLock = false;

    private boolean defenceMode = false;

    /** Supplies the demo-bot pattern in teleop; null falls back to the team wave. */
    private Supplier<DemoLedPattern> demoPattern = null;

    /** Speed mode for the bar at the end of the strip: 0 slow, 1 normal, 2 fast. */
    private IntSupplier speedLevel = () -> 1;

    private final LedFrame frame = new LedFrame(LEDsConstants.kNumLEDs);

    // endregion

    // region Constructor

    public LEDSubsystem() {
        led = new AddressableLED(LEDs.kPort);
        ledBuffer = new AddressableLEDBuffer(LEDsConstants.kNumLEDs);
        led.setLength(ledBuffer.getLength());
        led.setData(ledBuffer);
        led.start();

        if (RobotBase.isSimulation()) {
            initSim();
        }
    }

    private void initSim() {
        ledSim = new LoggedMechanism2d(LEDsConstants.kNumLEDs, 1);
        LoggedMechanismRoot2d root = ledSim.getRoot("LEDs", 0, 0.5);
        ledLigaments = new LoggedMechanismLigament2d[LEDsConstants.kNumLEDs];
        for (int i = 0; i < LEDsConstants.kNumLEDs; i++) {
            ledLigaments[i] =
                    new LoggedMechanismLigament2d("LED " + i, 1, 0, 20, new Color8Bit(Color.kBlack));
            if (i == 0) {
                root.append(ledLigaments[i]);
            } else {
                ledLigaments[i - 1].append(ledLigaments[i]);
            }
        }
        Logger.recordOutput("LED_Sim_Mechanism", ledSim);
    }

    // endregion

    // region Lifecycle

    @Override
    public void periodic() {
        double now = Timer.getFPGATimestamp();
        frame.clear();

        // In tuning mode, keep LEDs off to avoid distraction in the pit.
        if (!Constants.tuningMode) {
            // Keep alliance color up to date when connected to FMS.
            if (DriverStation.isFMSAttached()) {
                allianceColor =
                        DriverStation.getAlliance()
                                .map(a -> a == Alliance.Blue ? Color.kBlue : Color.kRed)
                                .orElse(Color.kCyan);
            }

            DemoLedPattern pattern = demoPattern != null ? demoPattern.get() : null;
            switch (selectMode(
                    DriverStation.isDisabled(),
                    DriverStation.isAutonomous(),
                    pattern != null && pattern.isCritical(),
                    defenceMode,
                    pattern != null)) {
                case DISABLED ->
                        // Attract mode while waiting: wave, twinkles, rainbow sweep every 20 s.
                        DemoLedRenderer.renderAttract(
                                frame, DriverStation.isFMSAttached() ? allianceColor : null, now);
                case AUTO -> DemoLedRenderer.renderAuto(frame, now);
                case DEFENCE -> DemoLedRenderer.renderDefence(frame, now);
                case CRITICAL, DEMO -> {
                    Logger.recordOutput("LED/DemoPattern", pattern.name());
                    DemoLedRenderer.renderDemo(frame, pattern, speedLevel.getAsInt(), now);
                }
                case ATTRACT -> DemoLedRenderer.renderAttract(frame, null, now);
            }
        }

        writeFrame();
        led.setData(ledBuffer);

        if (RobotBase.isSimulation()) {
            updateSim();
        }
    }

    enum Mode {
        DISABLED,
        AUTO,
        CRITICAL,
        DEFENCE,
        DEMO,
        ATTRACT
    }

    /** Top-level priority: critical warnings (low battery, fault) beat defence mode and the rest. */
    static Mode selectMode(
            boolean disabled,
            boolean auto,
            boolean demoCritical,
            boolean defence,
            boolean hasDemoPattern) {
        if (disabled) return Mode.DISABLED;
        if (auto) return Mode.AUTO;
        if (demoCritical) return Mode.CRITICAL;
        if (defence) return Mode.DEFENCE;
        return hasDemoPattern ? Mode.DEMO : Mode.ATTRACT;
    }

    /** Copies the frame into the strip buffer, applying gamma to every channel. */
    private void writeFrame() {
        for (int i = 0; i < LEDsConstants.kNumLEDs; i++) {
            ledBuffer.setRGB(
                    i,
                    LedFrame.toByte(frame.red(i)),
                    LedFrame.toByte(frame.green(i)),
                    LedFrame.toByte(frame.blue(i)));
        }
    }

    private void updateSim() {
        if (ledSim == null || ledLigaments == null) return;
        for (int i = 0; i < LEDsConstants.kNumLEDs; i++) {
            ledLigaments[i].setColor(ledBuffer.getLED8Bit(i));
        }
        Logger.recordOutput("LED_Sim_Mechanism", ledSim);
    }

    // endregion

    // region Public API

    /** Set where the demo-bot LED pattern comes from (armed, tag, shooting, battery). */
    public void setDemoPatternSupplier(Supplier<DemoLedPattern> supplier) {
        this.demoPattern = supplier;
    }

    /** Set where the speed-mode bar level comes from (0 slow, 1 normal, 2 fast). */
    public void setSpeedLevelSupplier(IntSupplier supplier) {
        this.speedLevel = supplier;
    }

    /** Command to set the intaking LED flag. */
    public Command setIntakingLEDCommand(BooleanSupplier on) {
        return this.runOnce(
                () -> {
                    clearState();
                    intaking = on.getAsBoolean();
                });
    }

    /** Command to set the aim-lock LED flag. */
    public Command setAimLockLEDCommand(BooleanSupplier on) {
        return this.runOnce(
                () -> {
                    clearState();
                    aimLock = on.getAsBoolean();
                });
    }

    /** Command to set the defence-mode LED flag. */
    public Command setDefenceModeLEDCommand(BooleanSupplier on) {
        return this.runOnce(
                () -> {
                    clearState();
                    defenceMode = on.getAsBoolean();
                });
    }

    // endregion

    // region Private helpers

    private void clearState() {
        intaking = false;
        aimLock = false;
        defenceMode = false;
    }

    // endregion
}
