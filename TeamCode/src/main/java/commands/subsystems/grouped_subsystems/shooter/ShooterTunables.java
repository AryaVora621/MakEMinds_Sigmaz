package commands.subsystems.grouped_subsystems.shooter;

import commands.subsystems.turret.TurretAiming.ShotSource;

/**
 * Shot aiming settings: tolerances, distance table and ballistic model.
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 * Fields are not final on purpose: some change while running and unit tests change some.
 */
public final class ShooterTunables {
    private ShooterTunables() {}

    // ================= Shooter =================

    // ---- tolerances ----
    /** Chassis heading must be within this of the aim direction to count as aimed (turretless robots), degrees. */
    public static double HEADING_TOLERANCE_DEG = 3;

    // ================= ShotTable =================

    // ---- table (same number of rows in both arrays, nearest first) ----
    /** Distance from the turret to the aim point (inches), nearest first. PLACEHOLDER. */
    public static double[] TABLE_DISTANCE_IN = {36, 108};
    /** Flywheel RPM at each distance. PLACEHOLDER. */
    public static double[] TABLE_RPM = {2800, 3800};

    // ================= TurretAiming =================

    // ---- shot source ----
    /** PHYSICS = ballistic solver, TABLE = measured distance table (ShotTable). This is the ONE place to choose it. */
    public static ShotSource SHOT_SOURCE = ShotSource.PHYSICS;

    // ---- geometry ----
    /** Turret pivot offset from robot centre, robot frame +x forward (inches). */
    public static double PIVOT_OFFSET_X_IN = 0;
    /** Turret pivot offset from robot centre, robot frame +y left (inches). */
    public static double PIVOT_OFFSET_Y_IN = 0;
    /** Ball exit height above the tiles (inches). PLACEHOLDER: measure. */
    public static double EXIT_HEIGHT_IN = 12;                 // PLACEHOLDER

    // ---- launch elevation ----
    /** Fixed launch elevation of the shooter (degrees above horizontal); there is no hood. */
    public static double FIXED_LAUNCH_ELEVATION_DEG = 45;
    /** Accept shots that reach the target height still rising. Normally false. */
    public static boolean ALLOW_RISING_ARRIVAL = false;

    // ---- speed -> RPM (drag-free model, calibrate RPM_SCALE on the robot) ----
    /** Flywheel wheel radius (inches). PLACEHOLDER: measure. */
    public static double WHEEL_RADIUS_IN = 1.89;              // PLACEHOLDER
    /** Fraction of wheel surface speed that ends up as ball speed (0..1). PLACEHOLDER: calibrate. */
    public static double TRANSFER_EFFICIENCY = 0.45;          // PLACEHOLDER
    /** Multiplier on the computed RPM; tune until shots land. */
    public static double RPM_SCALE = 1.0;
    /** Highest RPM the flywheel may run; a shot needing more is flagged unreachable. Values above Flywheel.HARD_MAX_RPM (5000, in the Flywheel class, not tunable) are ignored: see Flywheel.maxRpm(). */
    public static double MAX_RPM = 5000;

    // ---- latency compensation ----
    /** Advance pose by velocity * LATENCY_S before solving. */
    public static boolean USE_LATENCY_COMPENSATION = true;
    /** Odometry loop + turret lag (seconds). Measure. */
    public static double LATENCY_S = 0.05;

    // ---- shoot on the move ----
    /** Off = aim as if the robot were standing still. */
    public static boolean USE_SHOOT_ON_THE_MOVE = true;
    /** Below this speed the robot counts as stationary (in/s). */
    public static double MIN_MOVE_SPEED_IN_S = 4;

    // ---- vision trim (camera on the turret, boresighted: tx IS the turret error) ----
    /** Apply camera tx trim to the turret angle. */
    public static boolean USE_VISION_TRIM = true;
    /** Degrees of turret trim per degree of tx. */
    public static double VISION_KP = 0.5;
    /** Sign applied to tx; flip to +1 if a robot test shows the opposite. */
    public static double VISION_TX_SIGN = -1;
    /** A bad read can never move the turret more than this (degrees). */
    public static double MAX_VISION_TRIM_DEG = 5;
}
