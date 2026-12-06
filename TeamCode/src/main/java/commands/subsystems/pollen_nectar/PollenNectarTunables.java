package commands.subsystems.pollen_nectar;

/**
 * Pollen / nectar switch: two rack servos that slide the shooter carriage and hold it in place.
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 *
 * Positions are raw servo positions, 0.0 to 1.0. Find them with the "Pollen Nectar Switch Tester" OpMode,
 * type them in below, and only then set ENABLED to true.
 */
public final class PollenNectarTunables {
    private PollenNectarTunables() {}

    /** Off until the positions below are measured: switched on, the servos move to them at INIT. */
    public static boolean ENABLED = false;

    /** True = the carriage only ever sits at the POLLEN positions; nectar requests (Y button) are ignored. */
    public static boolean POLLEN_ONLY = true;

    // ---- hardware ----
    /** Config name of the rear servo (A). PLACEHOLDER */
    public static String SERVO_A_NAME = "pollenNectarSwitchA";
    /** Config name of the forward servo (B). PLACEHOLDER */
    public static String SERVO_B_NAME = "pollenNectarSwitchB";
    public static boolean SERVO_A_REVERSED = false; // PLACEHOLDER
    public static boolean SERVO_B_REVERSED = false; // PLACEHOLDER

    // ---- positions while shooting POLLEN ----
    public static double POLLEN_MODE_SERVO_A = 0.5; // PLACEHOLDER
    public static double POLLEN_MODE_SERVO_B = 0.5; // PLACEHOLDER

    // ---- positions while shooting NECTAR ----
    public static double NECTAR_MODE_SERVO_A = 0.5; // PLACEHOLDER
    public static double NECTAR_MODE_SERVO_B = 0.5; // PLACEHOLDER

    // ---- tester ----
    /** Where a servo goes the first time you move it in the tester. */
    public static double TESTER_START_POSITION = 0.5;
}
