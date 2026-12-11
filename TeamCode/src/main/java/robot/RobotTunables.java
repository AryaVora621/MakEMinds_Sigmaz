package robot;

import commands.field.Alliance;

/**
 * Whole-robot settings: alliance, fire steadiness and diagnostics.
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 * Fields are not final on purpose: some change while running and unit tests change some.
 */
public final class RobotTunables {
    private RobotTunables() {}


    // ---- lineup ----
    /** Which alliance we shoot for (BLUE or RED). Red TeleOp and Blue TeleOp overwrite this when they start. */
    public static Alliance ALLIANCE = Alliance.BLUE;
    /**
     * true = aim at the cell on the half of the field the robot is on (no tracking, no buttons).
     * false = track the raised cell: autonomous flips it after each tip, the driver flips it with the D-pad.
     */
    public static boolean CELL_FROM_FIELD_SIDE = true;
    /** How far past the middle of the field (inches) the robot must be before the target switches sides. */
    public static double CELL_SIDE_HYSTERESIS_IN = 2;
    /** The target cell: true = the far-side cell of our hive. Set every loop when CELL_FROM_FIELD_SIDE is true. */
    public static boolean FAR_CELL_UP = true;

    // ---- fire steadiness ----
    /** Only feed a ball while the robot's filtered acceleration is below this (in/s^2); 0 to disable. */
    public static double FIRE_MAX_ACCEL_IN_S2 = 40;
    /** Smoothing of the acceleration estimate (0..1, higher = faster but noisier). */
    public static double ACCEL_FILTER_ALPHA = 0.25;

    // ---- diagnostics ----
    /** Show the list of unmeasured constants still at their defaults in telemetry. */
    public static boolean SHOW_PLACEHOLDER_WARNINGS = true;
    /** Append one CSV line per shot to FIRST_FOLDER/shotlog/shots_DATE.csv (disables itself on any error). Logs on the rising edge of feeding, at most once per SHOT_LOG_MIN_INTERVAL_MS. */
    public static boolean SHOT_LOG_ENABLED = false;
    /** Minimum milliseconds between two shot-log lines (feed rising edges closer than this are not logged). */
    public static long SHOT_LOG_MIN_INTERVAL_MS = 300;
}
