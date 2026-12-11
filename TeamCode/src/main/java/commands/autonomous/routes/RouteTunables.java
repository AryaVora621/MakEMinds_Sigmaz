package commands.autonomous.routes;

/**
 * Autonomous route settings. Poses are {x inches, y inches, heading degrees} in Pedro coordinates, written for the
 * RED alliance; blue uses the same poses turned 180 degrees about the field centre (the field is symmetric that way).
 * PLACEHOLDER: every pose here was worked out on paper from the field drawing. None has been driven.
 *
 * The shooter is fixed to the chassis, so every SHOOT_* pose already FACES the raised cell it shoots at (the
 * heading is the bearing to the target). RouteAuto still fine-turns to the solved aim heading at each stop.
 */
public final class RouteTunables {
    private RouteTunables() {}

    // ---- start and park ----
    /** Placed touching the red-side wall (rule G304), facing along the wall (+y). */
    public static double[] START = {7.5, 40, 90};
    /** Only for PARK from the start: keeps the robot off the wall on the way up to the loading zone. */
    public static double[] PARK_VIA = {14, 75, 90};
    /**
     * Partly inside the red loading zone. The robot keeps whatever heading it has when it parks, so this is far
     * enough from the wall (more than 10.6 in) for a 15 in robot at any heading.
     */
    public static double[] PARK = {11, 107, 90};

    // ---- tip 1: the preload (audience cell is up; the start is on its open side) ----
    /**
     * The robot cannot turn against the wall (its corners would hit it), so it first moves straight out, without
     * turning, to where a 15 in robot has room to spin (centre more than 10.6 in from the wall).
     */
    public static double[] SHOOT_START_VIA = {12, 40, 90};
    /** First shot: a little further out, turning to face the audience cell (bearing about 19 deg). */
    public static double[] SHOOT_START = {14, 40, 19};

    // ---- tip 2 (far cell is up; shoot from the far side of it) ----
    /** Pickup by the side wall: drive straight in from the first shot while turning to face the wall. */
    public static double[] SIDE_PICKUP = {17, 48.6, 180};
    /** First far-side stop, facing the far cell (bearing about -67 deg). */
    public static double[] SHOOT_FAR_A = {44, 124, -67};
    /** Pickup by the far wall. */
    public static double[] FAR_PICKUP = {48.6, 127, 90};
    /** Second far-side stop: backs off 2 in while turning to face the far cell (bearing about -74 deg). */
    public static double[] SHOOT_FAR_B = {48.6, 125, -74};

    // ---- tip 3 (audience cell is up again; shoot from the audience side of it) ----
    /** Keeps the run down the side clear of the hive. */
    public static double[] GARDEN_VIA = {34, 105, 100};
    public static double[] GARDEN_APPROACH = {36, 9.5, 180};
    public static double[] GARDEN = {17, 9.5, 180};
    /** Backs away from the audience wall without turning, so the turn to the shot has room. */
    public static double[] GARDEN_EXIT = {19, 13, 180};
    /** Facing the audience cell (bearing about 47 deg). */
    public static double[] SHOOT_AUDIENCE_A = {20.5, 14.5, 47};
    /** Floor under the audience cell, where balls land when the hive tips. A guess at where they roll. */
    public static double[] SWEEP_APPROACH = {36, 38, 0};
    public static double[] SWEEP = {54, 38, 0};
    /** Facing the audience cell (bearing about 60 deg). */
    public static double[] SHOOT_AUDIENCE_B = {40, 22, 60};

    // ---- speed and time ----
    /** Drive power cap, 0..1. Kept low for first runs; raise once the paths are proven. */
    public static double DRIVE_POWER = 0.5;
    /** Drive power cap while collecting. */
    public static double COLLECT_POWER = 0.3;
    /** Give up on one drive segment after this many seconds and carry on. */
    public static double DRIVE_TIMEOUT_S = 4.0;
    /** Longest wait for the shot to become ready (flywheel up to speed AND chassis turned to the aim heading). */
    public static double SHOOT_TIMEOUT_S = 4.0;
    /** Total feeding time per stop once the shot is ready. */
    public static double FEED_S = 1.5;
    /** Pause at the end of a pickup. */
    public static double COLLECT_DWELL_S = 0.5;
    public static double AUTO_LENGTH_S = 30;
    /** With this many seconds left, drop whatever is happening and drive to park. */
    public static double PARK_RESERVE_S = 6;
}
