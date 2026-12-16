package frc.robot.subsystems.lights;

/**
 * What the demo-bot LEDs show while enabled in teleop. One pattern at a time, highest priority
 * first. The same set and priority is used on Anubis and Rohpa. Kept free of hardware so the
 * priority rules are unit tested.
 */
public enum DemoLedPattern {
    /** Battery sagging: fast orange strobe. */
    LOW_BATTERY,
    /** Safe-stop or fault: red and white chase. */
    FAULT,
    /** Shot in progress (manual shot): white comet. */
    SHOOTING,
    /** Tag locked, shooter ready: pulsing green. */
    LOCKED,
    /** Aiming at the tag: green scanner. */
    AIMING,
    /** Demo gating is off, tag in view: purple with blue segments. */
    UNGATED_TAG,
    /** Demo gating is off, so arming does not matter: solid purple. */
    UNGATED,
    /** Armed, tag in view: amber with blue segments. */
    ARMED_TAG,
    /** Armed: amber that builds in from both ends. */
    ARMED,
    /** Disarmed, tag in view: dim red with blue segments. */
    DISARMED_TAG,
    /** Disarmed: breathing red. */
    DISARMED;

    /** Warnings that must stay visible over every other effect (intake, climb, defence). */
    public boolean isCritical() {
        return this == LOW_BATTERY || this == FAULT;
    }

    /**
     * Six-input form for callers that do not have a fault or tag-locked signal yet (both false).
     * Keeps the robot wiring in RobotContainer unchanged.
     */
    public static DemoLedPattern resolve(
            boolean lowBattery,
            boolean manualShot,
            boolean aiming,
            boolean demoGateOn,
            boolean armed,
            boolean tagSeen) {
        return resolve(lowBattery, false, manualShot, false, aiming, demoGateOn, armed, tagSeen);
    }

    /**
     * @param demoGateOn demo mode is on, so shooting needs the shooter armed
     * @param armed the shooter is armed
     */
    public static DemoLedPattern resolve(
            boolean lowBattery,
            boolean fault,
            boolean shooting,
            boolean locked,
            boolean aiming,
            boolean demoGateOn,
            boolean armed,
            boolean tagSeen) {
        if (lowBattery) return LOW_BATTERY;
        if (fault) return FAULT;
        if (shooting) return SHOOTING;
        if (locked) return LOCKED;
        if (aiming) return AIMING;
        if (!demoGateOn) return tagSeen ? UNGATED_TAG : UNGATED;
        if (armed) return tagSeen ? ARMED_TAG : ARMED;
        return tagSeen ? DISARMED_TAG : DISARMED;
    }
}
