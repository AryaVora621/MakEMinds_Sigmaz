package commands.subsystems.limelight;

/**
 * Limelight settings.
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 * Fields are not final on purpose: some change while running and unit tests change some.
 */
public final class LimelightTunables {
    private LimelightTunables() {}

    /** ON/OFF SWITCH. false = never initialized: no hardware is looked up and nothing runs. */
    public static boolean ENABLED = true;


    // ---- hardware ----
    /** Config name of the Limelight 3A. */
    public static String HARDWARE_NAME = "limelight";
    /** Limelight pipeline index to switch to at start. */
    public static int PIPELINE = 0;

    // ---- timing ----
    /** Ignore results older than this, ms. */
    public static double MAX_STALENESS_MS = 100;
}
