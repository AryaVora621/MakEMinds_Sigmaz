package robot;

/**
 * Every hardware config name on the robot. This is the ONLY place to change them.
 * Each name must match the Robot Controller configuration exactly (names are case-sensitive).
 * Rebuild and redeploy after editing. Motor directions stay in each subsystem's Tunables file.
 */
public final class HardwareNames {
    private HardwareNames() {}

    // ---- drivetrain ----
    public static String FRONT_LEFT = "frontLeft";
    public static String FRONT_RIGHT = "frontRight";
    public static String BACK_LEFT = "backLeft";
    public static String BACK_RIGHT = "backRight";

    // ---- odometry ----
    /** goBILDA Pinpoint computer. */
    public static String PINPOINT = "pinPoint";

    // ---- intake / transfer ----
    public static String INTAKE = "intake";
    public static String TRANSFER = "transfer";

    // ---- flywheel ----
    /** Flywheel motor A (its encoder is read). */
    public static String FLYWHEEL = "shooterA";
    /** Second flywheel motor. */
    public static String FLYWHEEL_B = "shooterB";            // PLACEHOLDER

    // ---- gate ----
    public static String GATE_SERVO = "gate";                 // PLACEHOLDER
    /** The gate servo's analog feedback input. */
    public static String GATE_FEEDBACK = "gateFeedback";      // PLACEHOLDER
}
