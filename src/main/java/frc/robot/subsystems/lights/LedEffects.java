package frc.robot.subsystems.lights;

import edu.wpi.first.wpilibj.util.Color;

/** Pure effect functions: each draws into a {@link LedFrame} for time {@code t} (seconds). */
public final class LedEffects {
    private LedEffects() {}

    /** Smooth brightness pulse between {@code lo} and {@code hi}. */
    public static void breathe(
            LedFrame f, Color c, double t, double periodSecs, double lo, double hi) {
        double k = 0.5 + 0.5 * Math.sin(2.0 * Math.PI * t / periodSecs);
        f.fill(c, lo + (hi - lo) * k);
    }

    /** Hard on/off blink; on for the second half of each period, matching the old strobe. */
    public static void strobe(LedFrame f, Color on, Color off, double t, double periodSecs) {
        boolean isOn = ((t % periodSecs) / periodSecs) > 0.5;
        f.fill(isOn ? on : off, 1.0);
    }

    /** Two-color traveling wave. Colors are mixed in linear light, gamma comes at output. */
    public static void wave(
            LedFrame f, Color c1, Color c2, double t, double cycleLength, double durationSecs) {
        double x = (1 - ((t % durationSecs) / durationSecs)) * 2.0 * Math.PI;
        double step = (2.0 * Math.PI) / cycleLength;
        for (int i = 0; i < f.length; i++) {
            x += step;
            double ratio = (Math.pow(Math.sin(x), 0.4) + 1.0) / 2.0;
            if (Double.isNaN(ratio)) {
                ratio = (-Math.pow(Math.sin(x + Math.PI), 0.4) + 1.0) / 2.0;
            }
            if (Double.isNaN(ratio)) {
                ratio = 0.5;
            }
            f.set(
                    i,
                    c1.red * (1 - ratio) + c2.red * ratio,
                    c1.green * (1 - ratio) + c2.green * ratio,
                    c1.blue * (1 - ratio) + c2.blue * ratio);
        }
    }

    /** Larson scanner: a bright head sweeps back and forth with a fading tail on a dim base. */
    public static void scanner(
            LedFrame f, Color c, double t, double periodSecs, double width, double baseBrightness) {
        f.fill(c, baseBrightness);
        double phase = (t % periodSecs) / periodSecs; // 0..1
        double tri = phase < 0.5 ? phase * 2 : (1 - phase) * 2; // 0..1..0
        double head = tri * (f.length - 1);
        for (int i = 0; i < f.length; i++) {
            double d = Math.abs(i - head) / width;
            if (d < 1.0) {
                f.add(i, c, (1.0 - d) * (1.0 - d));
            }
        }
    }

    /** Comet: a bright head runs from index 0 to the end, trailing a fading tail, then repeats. */
    public static void comet(
            LedFrame f, Color head, Color tail, double t, double periodSecs, double tailLength) {
        f.clear();
        double pos = ((t % periodSecs) / periodSecs) * (f.length + tailLength);
        for (int i = 0; i < f.length; i++) {
            double behind = pos - i;
            if (behind >= 0 && behind < tailLength) {
                double k = 1.0 - behind / tailLength;
                f.add(i, behind < 1.0 ? head : tail, k * k);
            }
        }
    }

    /** Alternating {@code segment}-long blocks of two colors that march along the strip. */
    public static void chase(
            LedFrame f, Color c1, Color c2, double t, int segment, double periodSecs) {
        int shift = (int) (((t % periodSecs) / periodSecs) * segment * 2);
        for (int i = 0; i < f.length; i++) {
            boolean first = (((i + shift) / segment) % 2) == 0;
            f.set(i, first ? c1 : c2, 1.0);
        }
    }

    /** Fills from both ends toward the middle, then empties; reads as "charging up". */
    public static void buildUp(LedFrame f, Color c, double t, double periodSecs, double base) {
        f.fill(c, base);
        double phase = (t % periodSecs) / periodSecs;
        int lit = (int) (phase * (f.length / 2.0 + 1));
        for (int i = 0; i < lit; i++) {
            f.set(i, c, 1.0);
            f.set(f.length - 1 - i, c, 1.0);
        }
    }

    /** Random-looking twinkles on a base color; deterministic for a given time so it is testable. */
    public static void sparkle(
            LedFrame f, Color base, double baseBrightness, Color spark, double t, double perSecond) {
        f.fill(base, baseBrightness);
        long tick = (long) Math.floor(t * perSecond);
        for (int s = 0; s < 3; s++) {
            int i = (int) Math.floorMod(hash(tick * 3 + s), (long) f.length);
            double fade = 1.0 - ((t * perSecond) - tick); // newest sparks are brightest
            f.add(i, spark, Math.max(fade, 0.3));
        }
    }

    /** Rotating rainbow across the strip. */
    public static void rainbow(LedFrame f, double t, double cyclesPerSecond, double brightness) {
        for (int i = 0; i < f.length; i++) {
            double hue = ((double) i / f.length + t * cyclesPerSecond) % 1.0;
            hsv(f, i, hue, brightness);
        }
    }

    /** Solid color with a second color overlaid on alternating segments (the old "tag seen"). */
    public static void overlaySegments(LedFrame f, Color overlay, int segment) {
        for (int i = 0; i < f.length; i++) {
            if ((i / segment) % 2 == 0) {
                f.set(i, overlay, 1.0);
            }
        }
    }

    /**
     * Speed-mode bar on the last pixels of the strip: {@code level} 0 = slow (1 block), 1 = normal
     * (2), 2 = fast (3), each block {@code block} pixels, in {@code color}.
     */
    public static void speedBar(LedFrame f, int level, int block, Color color) {
        int blocks = Math.max(0, Math.min(2, level)) + 1;
        for (int b = 0; b < 3; b++) {
            for (int k = 0; k < block; k++) {
                int i = f.length - 1 - (b * (block + 1)) - k;
                if (b < blocks) {
                    f.set(i, color, 1.0);
                } else {
                    f.set(i, color, 0.08);
                }
            }
        }
    }

    private static void hsv(LedFrame f, int i, double h, double v) {
        double h6 = h * 6.0;
        int sector = (int) Math.floor(h6) % 6;
        double frac = h6 - Math.floor(h6);
        double q = v * (1 - frac);
        double p2 = v * frac;
        switch (sector) {
            case 0 -> f.set(i, v, p2, 0);
            case 1 -> f.set(i, q, v, 0);
            case 2 -> f.set(i, 0, v, p2);
            case 3 -> f.set(i, 0, q, v);
            case 4 -> f.set(i, p2, 0, v);
            default -> f.set(i, v, 0, q);
        }
    }

    private static long hash(long x) {
        x ^= x >>> 33;
        x *= 0xff51afd7ed558ccdL;
        x ^= x >>> 33;
        x *= 0xc4ceb9fe1a85ec53L;
        x ^= x >>> 33;
        return x & Long.MAX_VALUE;
    }
}
