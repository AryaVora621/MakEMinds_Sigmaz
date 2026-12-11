package commands.subsystems.servo;

/**
 * Axon servo settings (used by the gate; shared by any other Axon servo added later).
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 * Fields are not final on purpose: some change while running and unit tests change some.
 */
public final class AxonServoTunables {
    private AxonServoTunables() {}


    // ---- feedback (analog absolute encoder) ----
    /** Feedback voltage at 0 degrees. */
    public static double FEEDBACK_V_MIN = 0.0; // PLACEHOLDER
    /** Feedback voltage at full scale. */
    public static double FEEDBACK_V_MAX = 3.3; // PLACEHOLDER
    /** Feedback angle in degrees at FEEDBACK_V_MAX. */
    public static double FEEDBACK_FULL_SCALE_DEG = 360; // PLACEHOLDER
    /**
     * Set true only after measuring feedback range, direction and offset on the robot. While false,
     * getPositionDeg()/atTarget() use the commanded angle and isStalled() is always false.
     */
    public static boolean FEEDBACK_CALIBRATED = false; // PLACEHOLDER

    // ---- travel / PWM ----
    /** Degrees the servo moves for position 0..1 (255 for 500-2500 us). */
    public static double TRAVEL_DEG = 255; // PLACEHOLDER
    /** PWM pulse width in microseconds at servo position 0. */
    public static double PWM_MIN_US = 500;
    /** PWM pulse width in microseconds at servo position 1. */
    public static double PWM_MAX_US = 2500;

    // ---- slew ----
    /** Max commanded speed in deg/s; 0 = no slew limit. */
    public static double SLEW_DEG_PER_S = 0; // PLACEHOLDER
    /** Max time step (seconds) used by slew math, so the first update after init or a pause does not jump. */
    public static double MAX_DT_S = 0.1;

    // ---- stall detection ----
    /** Stalled if the command is at target but feedback error stays above this many degrees for the timeout. */
    public static double STALL_TOLERANCE_DEG = 10; // PLACEHOLDER
    /** Stall timeout in milliseconds. */
    public static double STALL_TIMEOUT_MS = 750; // PLACEHOLDER

    // ---- calibration ----
    /** Record the feedback offset once, after command and feedback have been still for CALIBRATE_SETTLE_MS. */
    public static boolean FEEDBACK_CALIBRATE = false; // PLACEHOLDER
    /** Time in milliseconds command and feedback must be still before the offset is recorded. */
    public static double CALIBRATE_SETTLE_MS = 600; // PLACEHOLDER
    /** Feedback counts as still when it moves less than this many degrees between loops. */
    public static double CALIBRATE_STABLE_DEG = 1.0; // PLACEHOLDER
}
