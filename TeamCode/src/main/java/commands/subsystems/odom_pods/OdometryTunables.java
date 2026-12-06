package commands.subsystems.odom_pods;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

/**
 * Pinpoint odometry settings.
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 * Fields are not final on purpose: some change while running and unit tests change some.
 */
public final class OdometryTunables {
    private OdometryTunables() {}

    /** ON/OFF SWITCH. false = the Pinpoint and Pedro follower are not built (this also turns off flywheel and turret). */
    public static boolean ENABLED = true;


    // ---- hardware ----
    /** Config name of the Pinpoint computer. */
    public static String HARDWARE_NAME = "pinPoint"; // matches the Control Hub config (case-sensitive)
    /** Pod hardware used (sets ticks per mm). */
    public static GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;

    // ---- pod offsets ----
    /** Parallel pod's sideways offset from the tracking point, inches. Left of center = positive. PLACEHOLDER: unmeasured. */
    public static double PARALLEL_POD_OFFSET_IN = 0;
    /** Perpendicular pod's forward offset from the tracking point, inches. Ahead of center = positive. PLACEHOLDER: unmeasured. */
    public static double PERPENDICULAR_POD_OFFSET_IN = 0;

    // ---- encoder directions ----
    /** Parallel pod encoder direction (must increase when the robot drives forward). */
    public static GoBildaPinpointDriver.EncoderDirection PARALLEL_POD_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;
    /** Perpendicular pod encoder direction (must increase when the robot strafes left). */
    public static GoBildaPinpointDriver.EncoderDirection PERPENDICULAR_POD_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;
}
