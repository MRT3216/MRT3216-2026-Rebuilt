package frc.robot.subsystems.lights;

/**
 * What the demo-bot LEDs show while enabled in teleop. One pattern at a time, highest priority wins:
 * low battery, manual shot, aiming at the tag, then armed or disarmed (each with a blue overlay when
 * the demo tag is in view). Kept free of hardware so the priority rules are unit tested.
 */
public enum DemoLedPattern {
    /** Battery sagging: fast orange strobe. */
    LOW_BATTERY,
    /** Manual (crowd) shot in progress: white strobe. */
    MANUAL_SHOT,
    /** Aiming and shooting at the tag: solid green. */
    AIMING,
    /** Demo gating is off (shooting not gated by arming), tag in view: purple with blue segments. */
    UNGATED_TAG,
    /** Demo gating is off, so arming does not matter: solid purple. */
    UNGATED,
    /** Armed, tag in view: amber with blue segments. */
    ARMED_TAG,
    /** Armed: solid amber. */
    ARMED,
    /** Disarmed, tag in view: red with blue segments. */
    DISARMED_TAG,
    /** Disarmed: breathing red. */
    DISARMED;

    /**
     * @param demoGateOn demo mode is on, so shooting needs the shooter armed
     * @param armed the shooter is physically armed (the Back-button state), whatever demo mode says
     */
    public static DemoLedPattern resolve(
            boolean lowBattery,
            boolean manualShot,
            boolean aiming,
            boolean demoGateOn,
            boolean armed,
            boolean tagSeen) {
        if (lowBattery) return LOW_BATTERY;
        if (manualShot) return MANUAL_SHOT;
        if (aiming) return AIMING;
        if (!demoGateOn) return tagSeen ? UNGATED_TAG : UNGATED;
        if (armed) return tagSeen ? ARMED_TAG : ARMED;
        return tagSeen ? DISARMED_TAG : DISARMED;
    }
}
