package frc.robot.subsystems.lights;

import edu.wpi.first.wpilibj.util.Color;

/**
 * Draws the demo LED look into a {@link LedFrame}. The same file is used on Anubis and Rohpa. No
 * hardware here, so it is unit tested.
 */
public final class DemoLedRenderer {
    private DemoLedRenderer() {}

    private static final Color TEAL = new Color(0.0, 0.75, 0.72);
    private static final Color ORANGE = new Color(1.0, 0.45, 0.0);
    private static final Color AMBER = new Color(1.0, 0.65, 0.0);
    private static final Color GREEN = new Color(0.0, 1.0, 0.1);
    private static final Color RED = new Color(1.0, 0.0, 0.0);
    private static final Color BLUE = new Color(0.0, 0.2, 1.0);
    private static final Color PURPLE = new Color(0.6, 0.0, 1.0);
    private static final Color WHITE = new Color(1.0, 1.0, 1.0);

    /** Seconds between rainbow sweeps in attract mode, and how long each lasts. */
    static final double RAINBOW_EVERY_SECS = 20.0;

    static final double RAINBOW_LASTS_SECS = 4.0;

    /** One demo pattern, with the speed-mode bar (0 slow, 1 normal, 2 fast) drawn on top. */
    public static void renderDemo(LedFrame f, DemoLedPattern p, int speedLevel, double t) {
        switch (p) {
            case LOW_BATTERY -> LedEffects.strobe(f, ORANGE, new Color(0, 0, 0), t, 0.25);
            case FAULT -> LedEffects.chase(f, RED, WHITE, t, 4, 0.4);
            case SHOOTING -> LedEffects.comet(f, WHITE, AMBER, t, 0.5, Math.max(6, f.length / 4.0));
            case LOCKED -> LedEffects.breathe(f, GREEN, t, 0.8, 0.55, 1.0);
            case AIMING -> LedEffects.scanner(f, GREEN, t, 0.9, Math.max(4, f.length / 8.0), 0.08);
            case UNGATED -> f.fill(PURPLE, 0.8);
            case UNGATED_TAG -> {
                f.fill(PURPLE, 0.8);
                LedEffects.overlaySegments(f, BLUE, 5);
            }
            case ARMED -> LedEffects.buildUp(f, AMBER, t, 1.5, 0.2);
            case ARMED_TAG -> {
                f.fill(AMBER, 0.9);
                LedEffects.overlaySegments(f, BLUE, 5);
            }
            case DISARMED_TAG -> {
                f.fill(RED, 0.4);
                LedEffects.overlaySegments(f, BLUE, 5);
            }
            case DISARMED -> LedEffects.breathe(f, RED, t, 3.0, 0.1, 0.45);
        }
        LedEffects.speedBar(f, speedLevel, 2, WHITE);
    }

    /**
     * Disabled attract mode: teal and orange wave (alliance color replaces teal on a real field),
     * twinkles on top, and a rainbow sweep every {@link #RAINBOW_EVERY_SECS} seconds.
     */
    public static void renderAttract(LedFrame f, Color allianceOrNull, double t) {
        if ((t % RAINBOW_EVERY_SECS) > RAINBOW_EVERY_SECS - RAINBOW_LASTS_SECS) {
            LedEffects.rainbow(f, t, 0.5, 0.8);
            return;
        }
        Color first = allianceOrNull != null ? allianceOrNull : TEAL;
        LedEffects.wave(f, first, ORANGE, t, 15.0, 2.0);
        // Sparkles are added on top of the wave.
        LedFrame sparks = new LedFrame(f.length);
        LedEffects.sparkle(sparks, new Color(0, 0, 0), 0.0, WHITE, t, 6.0);
        for (int i = 0; i < f.length; i++) {
            f.add(i, new Color(sparks.red(i), sparks.green(i), sparks.blue(i)), 1.0);
        }
    }

    /** Autonomous: fast orange and teal wave so the crowd knows it is running. */
    public static void renderAuto(LedFrame f, double t) {
        LedEffects.wave(f, ORANGE, TEAL, t, 25.0, 0.25);
    }

    /** Defence mode: red and blue chase. */
    public static void renderDefence(LedFrame f, double t) {
        LedEffects.chase(f, RED, BLUE, t, 5, 0.4);
    }
}
