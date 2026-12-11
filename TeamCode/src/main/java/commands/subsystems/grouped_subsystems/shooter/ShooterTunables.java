package commands.subsystems.grouped_subsystems.shooter;

import commands.subsystems.grouped_subsystems.shooter.ShotAiming.ShotSource;

/**
 * Shot aiming settings: tolerances, chassis aim assist, distance table and ballistic model.
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 * Fields are not final on purpose: some change while running and unit tests change some.
 */
public final class ShooterTunables {
    private ShooterTunables() {}

    // ================= Shooter =================

    // ---- tolerances ----
    /** Chassis heading must be within this of the aim direction to count as aimed, degrees. */
    public static double HEADING_TOLERANCE_DEG = 3;
    /** TeleOp only: true = the gate waits until the chassis is within HEADING_TOLERANCE_DEG. Autonomous always waits. */
    public static boolean TELEOP_REQUIRES_AIM = false;

    // ================= AimAssist (TeleOp: hold the aim button and the chassis turns to the shot) =================
    // Tune with the "Tune 09: Aim Assist" OpMode.
    /** Turn power per degree of aim error. PLACEHOLDER. */
    public static double AIM_KP = 0.02;                       // PLACEHOLDER
    /** Smallest turn power that still moves the robot. PLACEHOLDER. */
    public static double AIM_MIN_POWER = 0.08;                // PLACEHOLDER
    /** Cap on the aim-assist turn power. */
    public static double AIM_MAX_POWER = 0.6;
    /** Inside this error the aim assist stops turning (keep it below HEADING_TOLERANCE_DEG), degrees. */
    public static double AIM_DEADBAND_DEG = 1.0;

    // ================= ShotTable =================

    // ---- table (same number of rows in both arrays, nearest first) ----
    // Fill in with the "Tune 10: Shot Table" OpMode.
    /** Distance from the robot to the aim point (inches), nearest first. PLACEHOLDER. */
    public static double[] TABLE_DISTANCE_IN = {36, 108};
    /** Flywheel RPM at each distance. PLACEHOLDER. */
    public static double[] TABLE_RPM = {2800, 3800};

    // ================= ShotAiming =================

    // ---- shot source ----
    /** PHYSICS = ballistic solver, TABLE = measured distance table (ShotTable). This is the ONE place to choose it. */
    public static ShotSource SHOT_SOURCE = ShotSource.PHYSICS;

    // ---- geometry ----
    /** Ball exit height above the tiles (inches). CAD 12/10 at riser 0; each riser step adds 2 mm. */
    public static double EXIT_HEIGHT_IN = 11.6;
    /** Ball exit point ahead of the robot centre (inches, negative = behind). CAD 12/10: 92 mm behind. */
    public static double EXIT_FORWARD_IN = -3.62;

    // ---- launch elevation ----
    /** Fixed launch elevation of the shooter (degrees above horizontal); there is no hood. */
    public static double FIXED_LAUNCH_ELEVATION_DEG = 60;     // CAD 12/10; the real angle is usually a few degrees lower
    /** Accept shots that reach the target height still rising. Normally false. */
    public static boolean ALLOW_RISING_ARRIVAL = false;

    // ---- speed -> RPM (drag-free model, calibrate RPM_SCALE on the robot) ----
    /** Flywheel wheel radius (inches): 96 mm goBILDA Hogback. */
    public static double WHEEL_RADIUS_IN = 1.89;
    /** Fraction of wheel surface speed that ends up as ball speed (0..1). PLACEHOLDER: calibrate. */
    public static double TRANSFER_EFFICIENCY = 0.50;          // PLACEHOLDER
    /** Multiplier on the computed RPM; tune until shots land. */
    public static double RPM_SCALE = 1.0;
    /** Highest RPM the flywheel may run; a shot needing more is flagged unreachable. Values above Flywheel.HARD_MAX_RPM (5000, in the Flywheel class, not tunable) are ignored: see Flywheel.maxRpm(). */
    public static double MAX_RPM = 5000;

    // ---- latency compensation ----
    /** Advance pose by velocity * LATENCY_S before solving. */
    public static boolean USE_LATENCY_COMPENSATION = true;
    /** Odometry loop + flywheel/feed lag (seconds). Measure. */
    public static double LATENCY_S = 0.05;

    // ---- shoot on the move ----
    /** Off = aim as if the robot were standing still. */
    public static boolean USE_SHOOT_ON_THE_MOVE = true;
    /** Below this speed the robot counts as stationary (in/s). */
    public static double MIN_MOVE_SPEED_IN_S = 4;
}
