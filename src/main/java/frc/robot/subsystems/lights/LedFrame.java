package frc.robot.subsystems.lights;

import edu.wpi.first.wpilibj.util.Color;

/**
 * One frame of LED colors in linear 0..1 floats, free of hardware so effects are unit tested.
 * Gamma 2.2 is applied once, in {@link #toByte}, so every effect (solids, strobes, waves) gets the
 * same correction and mixes are done in linear light.
 */
public final class LedFrame {
    public static final double GAMMA = 2.2;

    public final int length;
    private final float[] r;
    private final float[] g;
    private final float[] b;

    public LedFrame(int length) {
        this.length = length;
        r = new float[length];
        g = new float[length];
        b = new float[length];
    }

    public void clear() {
        for (int i = 0; i < length; i++) {
            set(i, 0, 0, 0);
        }
    }

    public void set(int i, double red, double green, double blue) {
        if (i < 0 || i >= length) return;
        r[i] = (float) clamp01(red);
        g[i] = (float) clamp01(green);
        b[i] = (float) clamp01(blue);
    }

    public void set(int i, Color c) {
        set(i, c.red, c.green, c.blue);
    }

    public void set(int i, Color c, double brightness) {
        set(i, c.red * brightness, c.green * brightness, c.blue * brightness);
    }

    /** Adds light to a pixel (clamped), so overlapping effects brighten instead of replacing. */
    public void add(int i, Color c, double brightness) {
        if (i < 0 || i >= length) return;
        set(i, r[i] + c.red * brightness, g[i] + c.green * brightness, b[i] + c.blue * brightness);
    }

    public void fill(Color c, double brightness) {
        for (int i = 0; i < length; i++) {
            set(i, c, brightness);
        }
    }

    public double red(int i) {
        return r[i];
    }

    public double green(int i) {
        return g[i];
    }

    public double blue(int i) {
        return b[i];
    }

    /** Linear 0..1 to a gamma-corrected 0..255 strip value. */
    public static int toByte(double linear) {
        return (int) Math.round(Math.pow(clamp01(linear), GAMMA) * 255.0);
    }

    static double clamp01(double v) {
        return v < 0 ? 0 : (v > 1 ? 1 : v);
    }
}
