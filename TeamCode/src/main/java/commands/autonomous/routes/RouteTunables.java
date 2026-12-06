package commands.autonomous.routes;

/**
 * Autonomous route settings. Poses are {x inches, y inches, heading degrees} in Pedro coordinates, written for the
 * RED alliance; blue uses the same poses turned 180 degrees about the field centre (the field is symmetric that way).
 * PLACEHOLDER: every pose here was worked out on paper from the field drawing. None has been driven.
 */
public final class RouteTunables {
    private RouteTunables() {}

    // ---- start and park ----
    /**
     * Placed touching the red-side wall (rule G304), facing along the wall (+y). Heading 90 is chosen so that the
     * turret can aim at the audience cell from here (bearing about -73 deg) and the route needs the fewest turns.
     */
    public static double[] START = {7.5, 40, 90};
    /** Only for PARK from the start: keeps the robot off the wall on the way up to the loading zone. */
    public static double[] PARK_VIA = {14, 75, 90};
    /** Partly inside the red loading zone. The robot keeps whatever heading it has when it parks. */
    public static double[] PARK = {9, 107, 90};

    // ---- tip 1: the preload is shot from the start, no driving (audience cell is up; start is on its open side) ----

    // ---- tip 2 (far cell is up; shoot from the far side of it) ----
    /** Drive straight in from the start while turning 90 deg to face the wall flower. */
    public static double[] SIDE_FLOWER = {17, 48.6, 180};
    /** First far-side stop (turret bearing about +98 deg). */
    public static double[] SHOOT_FAR_A = {44, 124, -165};
    public static double[] FAR_FLOWER = {48.6, 127, 90};
    /** Second far-side stop: backs off 2 in while turning so the turret can reach the cell. */
    public static double[] SHOOT_FAR_B = {48.6, 125, 30};

    // ---- tip 3 (audience cell is up again; shoot from the audience side of it) ----
    /** Keeps the run down the side clear of the hive. */
    public static double[] GARDEN_VIA = {34, 105, 100};
    public static double[] GARDEN_APPROACH = {36, 9.5, 180};
    public static double[] GARDEN = {17, 9.5, 180};
    public static double[] SHOOT_AUDIENCE_A = {18, 11, 150};
    /** Floor under the audience cell, where balls land when the hive tips. A guess at where they roll. */
    public static double[] SWEEP_APPROACH = {36, 38, 0};
    public static double[] SWEEP = {54, 38, 0};
    public static double[] SHOOT_AUDIENCE_B = {40, 22, 0};

    // ---- speed and time ----
    /** Drive power cap, 0..1. Kept low for first runs; raise once the paths are proven. */
    public static double DRIVE_POWER = 0.5;
    /** Drive power cap while collecting. */
    public static double COLLECT_POWER = 0.3;
    /** Give up on one drive segment after this many seconds and carry on. */
    public static double DRIVE_TIMEOUT_S = 4.0;
    /** Longest wait for the shot to become ready. */
    public static double SHOOT_TIMEOUT_S = 3.0;
    /** Total feeding time per stop once the shot is ready. */
    public static double FEED_S = 1.5;
    /** Pause at the end of a pickup. */
    public static double COLLECT_DWELL_S = 0.5;
    public static double AUTO_LENGTH_S = 30;
    /** With this many seconds left, drop whatever is happening and drive to park. */
    public static double PARK_RESERVE_S = 6;
}
