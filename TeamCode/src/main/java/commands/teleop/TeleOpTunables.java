package commands.teleop;

/**
 * Two-player teleop settings.
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 * Fields are not final on purpose: some change while running and unit tests change some.
 */
public final class TeleOpTunables {
    private TeleOpTunables() {}


    // ---- start pose (used if autonomous did not run first) ----
    /** Fallback start X in inches (Pedro coordinates). PLACEHOLDER: set to your teleop start. */
    public static double FALLBACK_X_IN = 72;   // PLACEHOLDER
    /** Fallback start Y in inches (Pedro coordinates). PLACEHOLDER: set to your teleop start. */
    public static double FALLBACK_Y_IN = 12;   // PLACEHOLDER
    /** Fallback start heading in radians (Pedro coordinates). PLACEHOLDER. */
    public static double FALLBACK_HEADING_RAD = Math.PI / 2;   // PLACEHOLDER

    // ---- gamepad ----
    /** Gamepad2 right trigger value (0..1) above which it counts as pressed (fire / feed). */
    public static double TRIGGER_PRESS_THRESHOLD = 0.5;
}
