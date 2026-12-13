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
import frc.robot.util.HubShiftUtil;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

/**
 * LED subsystem — drives addressable LEDs based on robot state and hub shift timing.
 *
 * <p>Pattern priority (highest first):
 *
 * <ol>
 *   <li>Disabled — slow teal/orange team wave
 *   <li>Autonomous — fast orange/cyan wave
 *   <li>Defence mode — red/blue strobe
 *   <li>Intaking — purple strobe
 *   <li>Aim lock — solid green
 *   <li>Shift ending (≤5 s remaining) — fast orange strobe warning
 *   <li>Shift active — green/black wave ("go score!")
 *   <li>Shift inactive — dim alliance color
 * </ol>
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

    // endregion

    // region Constants

    private static final double WAVE_EXPONENT = 0.4;
    private static final double WAVE_FAST_CYCLE_LENGTH = 25.0;
    private static final double WAVE_FAST_DURATION = 0.25;
    private static final double WAVE_ALLIANCE_CYCLE_LENGTH = 15.0;
    private static final double WAVE_ALLIANCE_DURATION = 2.0;
    private static final double STROBE_FAST_DURATION = 0.5;
    private static final double STROBE_DEFENCE_DURATION = 0.4;

    /** Seconds before a shift transition at which the warning strobe begins. */
    private static final double SHIFT_WARNING_SECS = 5.0;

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
        // In tuning mode, keep LEDs off to avoid distraction in the pit.
        if (Constants.tuningMode) {
            setColor(Color.kBlack);
            led.setData(ledBuffer);
            return;
        }

        // Default to off — overwritten by whichever pattern wins below.
        setColor(Color.kBlack);

        // Keep alliance color up to date when connected to FMS.
        if (DriverStation.isFMSAttached()) {
            allianceColor =
                    DriverStation.getAlliance()
                            .map(a -> a == Alliance.Blue ? Color.kBlue : Color.kRed)
                            .orElse(Color.kCyan);
        }

        if (DriverStation.isDisabled()) {
            // Slow team-spirit wave while waiting on the field.
            wave(Color.kCyan, Color.kDarkOrange, WAVE_ALLIANCE_CYCLE_LENGTH, WAVE_ALLIANCE_DURATION);
        } else if (DriverStation.isAutonomous()) {
            // Fast wave so the audience knows auto is running.
            wave(Color.kDarkOrange, Color.kCyan, WAVE_FAST_CYCLE_LENGTH, WAVE_FAST_DURATION);
        } else {
            // ── Teleop ──────────────────────────────────────────────────────
            // Defence mode (X held) overrides everything; otherwise show the demo state.
            if (defenceMode) {
                strobe(Color.kRed, Color.kBlue, STROBE_DEFENCE_DURATION);
            } else if (demoPattern != null) {
                renderDemoPattern(demoPattern.get());
            } else {
                wave(Color.kCyan, Color.kDarkOrange, WAVE_ALLIANCE_CYCLE_LENGTH, WAVE_ALLIANCE_DURATION);
            }
        }

        // Push the buffer to the LED strip.
        led.setData(ledBuffer);

        if (RobotBase.isSimulation()) {
            updateSim();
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

    /**
     * Hub-shift-aware teleop pattern.
     *
     * <ul>
     *   <li>Shift ending (≤5 s) — fast orange strobe so the driver prepares for the transition
     *   <li>Shift active — green wave = "go score!"
     *   <li>Shift inactive — dim alliance color = "hold / pass"
     * </ul>
     */
    private void applyShiftPattern() {
        var shift = HubShiftUtil.getShiftedShiftInfo();

        if (shift.remainingTime() <= SHIFT_WARNING_SECS && shift.remainingTime() > 0) {
            // Approaching a shift boundary — fast warning strobe.
            strobe(Color.kOrange, STROBE_FAST_DURATION);
        } else if (shift.active()) {
            // Our shift is live — green wave signals "go score!"
            wave(Color.kGreen, Color.kBlack, WAVE_FAST_CYCLE_LENGTH, WAVE_FAST_DURATION);
        } else {
            // Not our shift — dim alliance color.
            setColor(dim(allianceColor, 0.25));
        }
    }

    private void renderDemoPattern(DemoLedPattern pattern) {
        Logger.recordOutput("LED/DemoPattern", pattern.name());
        switch (pattern) {
            case LOW_BATTERY -> strobe(Color.kDarkOrange, 0.25);
            case MANUAL_SHOT -> strobe(Color.kWhite, 0.2);
            case AIMING -> setColor(Color.kGreen);
            case UNGATED -> setColor(Color.kPurple);
            case UNGATED_TAG -> {
                setColor(Color.kPurple);
                applyOverlayAlternate(Color.kBlue, 5);
            }
            case ARMED -> setColor(Color.kOrange);
            case ARMED_TAG -> {
                setColor(Color.kOrange);
                applyOverlayAlternate(Color.kBlue, 5);
            }
            case DISARMED_TAG -> {
                setColor(dim(Color.kRed, 0.4));
                applyOverlayAlternate(Color.kBlue, 5);
            }
            case DISARMED -> {
                // Slow "breathing" red so a disarmed robot is obvious but not glaring.
                double breath = 0.25 + 0.2 * (0.5 + 0.5 * Math.sin(Timer.getFPGATimestamp() * 2.0));
                setColor(dim(Color.kRed, breath));
            }
        }
    }

    private void clearState() {
        intaking = false;
        aimLock = false;
        defenceMode = false;
    }

    /** Return a dimmed copy of the given color (brightness 0.0–1.0). */
    private static Color dim(Color color, double brightness) {
        return new Color(color.red * brightness, color.green * brightness, color.blue * brightness);
    }

    private void setColor(Color color) {
        for (int i = 0; i < LEDsConstants.kNumLEDs; i++) {
            ledBuffer.setLED(i, color);
        }
    }

    /** Overlays a solid color onto alternating segments of the given length. */
    private void applyOverlayAlternate(Color overlayColor, int segmentLength) {
        for (int i = 0; i < LEDsConstants.kNumLEDs; i++) {
            if ((i / segmentLength) % 2 == 0) {
                ledBuffer.setLED(i, overlayColor);
            }
        }
    }

    private void wave(Color c1, Color c2, double cycleLength, double duration) {
        double x = (1 - ((Timer.getFPGATimestamp() % duration) / duration)) * 2.0 * Math.PI;
        double xDiffPerLed = (2.0 * Math.PI) / cycleLength;

        for (int i = 0; i < LEDsConstants.kNumLEDs; i++) {
            x += xDiffPerLed;
            double ratio = (Math.pow(Math.sin(x), WAVE_EXPONENT) + 1.0) / 2.0;

            if (Double.isNaN(ratio)) {
                ratio = (-Math.pow(Math.sin(x + Math.PI), WAVE_EXPONENT) + 1.0) / 2.0;
            }
            if (Double.isNaN(ratio)) {
                ratio = 0.5;
            }

            // 1. Linearly mix the raw 0.0-1.0 channel values
            double rMix = (c1.red * (1 - ratio)) + (c2.red * ratio);
            double gMix = (c1.green * (1 - ratio)) + (c2.green * ratio);
            double bMix = (c1.blue * (1 - ratio)) + (c2.blue * ratio);

            // 2. Apply a Gamma 2.2 correction curve to prevent the pink/white blowout
            int red = (int) Math.round(Math.pow(rMix, 2.2) * 255);
            int green = (int) Math.round(Math.pow(gMix, 2.2) * 255);
            int blue = (int) Math.round(Math.pow(bMix, 2.2) * 255);

            ledBuffer.setRGB(i, red, green, blue);
        }
    }

    private void strobe(Color color, double duration) {
        strobe(color, Color.kBlack, duration);
    }

    private void strobe(Color c1, Color c2, double duration) {
        boolean on = ((Timer.getFPGATimestamp() % duration) / duration) > 0.5;
        setColor(on ? c1 : c2);
    }

    // endregion
}
