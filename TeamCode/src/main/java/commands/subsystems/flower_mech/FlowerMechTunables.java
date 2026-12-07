package commands.subsystems.flower_mech;

/**
 * Flower-emptying arm settings.
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 * Fields are not final on purpose: some change while running and unit tests change some.
 */
public final class FlowerMechTunables {
    private FlowerMechTunables() {}

    /** ON/OFF SWITCH. false = never initialized: no hardware is looked up and nothing runs. */
    public static boolean ENABLED = false;

    /** 2 = both servos, 1 = only A. */
    public static int SERVO_COUNT = 1;

    // ---- hardware ----
    /** Config name of servo A. */
    public static String SERVO_A_NAME = "flowerServoA";     // PLACEHOLDER
    /** Config name of servo B (only used when SERVO_COUNT >= 2). */
    public static String SERVO_B_NAME = "flowerServoB";     // PLACEHOLDER
    /** Config name of servo A's analog feedback input. */
    public static String FEEDBACK_A_NAME = "flowerFeedbackA"; // PLACEHOLDER
    /** Config name of servo B's analog feedback input. */
    public static String FEEDBACK_B_NAME = "flowerFeedbackB"; // PLACEHOLDER

    // ---- directions ----
    /** True if servo B is mounted mirrored and must be reversed. */
    public static boolean SERVO_B_REVERSED = true;          // PLACEHOLDER

    // ---- positions ----
    /** Servo A stowed angle, degrees. */
    public static double A_STOW_DEG = 0;      // PLACEHOLDER
    /** Servo A deployed angle, degrees. */
    public static double A_DEPLOY_DEG = 120;  // PLACEHOLDER
    /** Servo B stowed angle, degrees. */
    public static double B_STOW_DEG = 0;      // PLACEHOLDER
    /** Servo B deployed angle, degrees. */
    public static double B_DEPLOY_DEG = 120;  // PLACEHOLDER

    // ---- timing / speed ----
    /** Time held at the deployed position before stowing, ms. */
    public static double DWELL_MS = 500;      // PLACEHOLDER
    /** This mechanism's own slew rate (servo A degrees per second); 0 = none (jump to goal). */
    public static double SLEW_DEG_PER_S = 300; // PLACEHOLDER
    /** Cap on the time step so the first update after init or a pause cannot jump, seconds. */
    public static double MAX_DT_S = 0.1;

    // ---- tolerances / faults ----
    /** Allowed disagreement between A and B (in A degrees) before the sync timer runs. */
    public static double SYNC_TOL_DEG = 10;   // PLACEHOLDER
    /** A/B disagreement longer than this latches a fault, ms. */
    public static double SYNC_FAULT_MS = 250; // PLACEHOLDER
    /** Servo counts as at target within this many degrees. */
    public static double AT_TARGET_TOL_DEG = 3; // PLACEHOLDER
    /** After clearFault() no fault can re-latch for this long, seconds. */
    public static double FAULT_GRACE_S = 1.0; // PLACEHOLDER
    /** Trusted feedback only: if servos are not at target this long after the command arrived, carry on anyway, ms. 0 = wait forever. */
    public static double ARRIVE_TIMEOUT_MS = 1000; // PLACEHOLDER
}
