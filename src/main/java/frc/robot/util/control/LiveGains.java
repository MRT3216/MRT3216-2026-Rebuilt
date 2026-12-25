package frc.robot.util.control;

import frc.robot.util.LoggedTunableNumber;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * A mechanism's gains that can be typed on the dashboard while the robot runs, under {@code
 * /Tuning/<mechanism>/<name>}. Only in tuning mode; otherwise every value stays at the one in the
 * code.
 *
 * <p>A value outside its allowed range is not used: the last good one stays in force and {@code
 * Tuning/<mechanism>/Message} says so. Nothing is saved, so copy good values into the constants
 * file before the robot restarts.
 */
public final class LiveGains {
    private static final class Gain {
        final DoubleSupplier number;
        final double lowest;
        final double highest;
        double typed;
        double used;

        Gain(DoubleSupplier number, double value, double lowest, double highest) {
            this.number = number;
            this.lowest = lowest;
            this.highest = highest;
            this.typed = value;
            this.used = value;
        }
    }

    private final String mechanism;
    private final boolean tuning;
    private final Map<String, Gain> gains = new LinkedHashMap<>();

    /**
     * @param mechanism name used in the dashboard keys, for example "Turret"
     * @param tuning true to put the numbers on the dashboard
     */
    public LiveGains(String mechanism, boolean tuning) {
        this.mechanism = mechanism;
        this.tuning = tuning;
    }

    /**
     * Add one number.
     *
     * @param name name on the dashboard, for example "kP"
     * @param value the value in the code
     * @param lowest smallest value accepted
     * @param highest largest value accepted
     * @return this, for chaining
     */
    public LiveGains add(String name, double value, double lowest, double highest) {
        LoggedTunableNumber number = new LoggedTunableNumber(mechanism + "/" + name, value, tuning);
        return add(name, number::get, value, lowest, highest);
    }

    /** Add one number read from anywhere, so tests need no dashboard. */
    LiveGains add(String name, DoubleSupplier number, double value, double lowest, double highest) {
        if (!(value >= lowest && value <= highest)) {
            throw new IllegalArgumentException(name + " in the code is outside its own range");
        }
        gains.put(name, new Gain(number, value, lowest, highest));
        return this;
    }

    /**
     * Read the dashboard. Call every loop.
     *
     * @return true when a value in use changed, so the caller must apply them
     */
    public boolean update() {
        boolean changed = false;
        for (Map.Entry<String, Gain> entry : gains.entrySet()) {
            Gain gain = entry.getValue();
            double value = gain.number.getAsDouble();
            if (value == gain.typed || (Double.isNaN(value) && Double.isNaN(gain.typed))) {
                continue;
            }
            gain.typed = value;
            if (value >= gain.lowest && value <= gain.highest) { // false for NaN
                changed |= value != gain.used;
                gain.used = value;
            }
        }
        return changed;
    }

    /** The value in use. */
    public double get(String name) {
        return gains.get(name).used;
    }

    /** "OK", or which typed value was refused and what is used instead. */
    public String message() {
        for (Map.Entry<String, Gain> entry : gains.entrySet()) {
            Gain gain = entry.getValue();
            if (gain.typed != gain.used) {
                return String.format(
                        "%s must be %s to %s. Still using %s",
                        entry.getKey(), show(gain.lowest), show(gain.highest), show(gain.used));
            }
        }
        return "OK";
    }

    /** The values in use on one line, to copy into the code. */
    public String inUse() {
        StringBuilder text = new StringBuilder();
        gains.forEach(
                (name, gain) ->
                        text.append(text.isEmpty() ? "" : "  ")
                                .append(name)
                                .append(' ')
                                .append(show(gain.used)));
        return text.toString();
    }

    /** Log what is in use. Call at startup and every loop in tuning mode. */
    public void log() {
        Logger.recordOutput("Tuning/" + mechanism + "/InUse", inUse());
        Logger.recordOutput("Tuning/" + mechanism + "/Message", message());
    }

    /** A number without needless zeros: 60, 0.25, 0.049. */
    public static String show(double value) {
        String text = String.format("%.3f", value);
        return text.contains(".") ? text.replaceAll("0+$", "").replaceAll("\\.$", "") : text;
    }
}
