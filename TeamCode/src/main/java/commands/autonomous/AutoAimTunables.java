package commands.autonomous;

/**
 * autoAim autonomous command settings.
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 * Fields are not final on purpose: some change while running and unit tests change some.
 */
public final class AutoAimTunables {
    private AutoAimTunables() {}


    // ---- timing ----
    /** Upper bound, seconds, on how long autoAim waits for the flywheel and the chassis aim to be ready, so auto never hangs. PLACEHOLDER: not tuned on robot. */
    public static double TIMEOUT_S = 4.0;   // matches sim AUTOAIM_DEFAULTS.timeoutSec (was 3.0)
    /** With shootAfter, the maximum seconds the command keeps tracking and feeding before it returns. PLACEHOLDER: not tuned on robot. */
    public static double SHOOT_AFTER_MAX_S = 5.0;

    // ---- chassis aim ----
    /** ChassisAim re-issues the follower's heading hold only when the aim heading has moved by more than this (degrees). */
    public static double AIM_REHOLD_DEG = 1.0;

    // ---- behaviour ----
    /** If true, transfer turns on as soon as the command starts (matches the sim); if false, only once aligned. PLACEHOLDER: behaviour choice, not tuned on robot. */
    public static boolean TRANSFER_ON_START = false;
}
