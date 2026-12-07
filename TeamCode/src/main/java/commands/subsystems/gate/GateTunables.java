package commands.subsystems.gate;

/**
 * Gate settings.
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 * Fields are not final on purpose: some change while running and unit tests change some.
 */
public final class GateTunables {
    private GateTunables() {}

    /** ON/OFF SWITCH. false = never initialized: no hardware is looked up and nothing runs. */
    public static boolean ENABLED = false;

    // ---- hardware ----
    /** Config name of the gate servo. */
    public static String SERVO_NAME = "gate";               // PLACEHOLDER
    /** Config name of the servo's analog feedback input. */
    public static String FEEDBACK_NAME = "gateFeedback";    // PLACEHOLDER

    // ---- directions ----
    /** True to reverse the servo direction. */
    public static boolean SERVO_REVERSED = false;           // PLACEHOLDER

    // ---- positions ----
    /** Servo angle when open, degrees. */
    public static double OPEN_DEG = 90;                     // PLACEHOLDER
    /** Servo angle when closed, degrees. */
    public static double CLOSED_DEG = 0;                    // PLACEHOLDER

    // ---- tolerances / timing ----
    /** Servo counts as at target within this many degrees. */
    public static double AT_TARGET_TOL_DEG = 3;             // PLACEHOLDER
    /** Cap on the time step so the first update after init or a pause cannot jump, seconds. */
    public static double MAX_DT_S = 0.1;
}
