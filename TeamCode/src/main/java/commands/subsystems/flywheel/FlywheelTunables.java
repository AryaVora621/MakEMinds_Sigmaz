package commands.subsystems.flywheel;

/**
 * Flywheel hardware, limits and velocity PIDF settings.
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 * Fields are not final on purpose: some change while running and unit tests change some.
 */
public final class FlywheelTunables {
    private FlywheelTunables() {}

    /** ON/OFF SWITCH. false = never initialized: no hardware is looked up and nothing runs. In TeleOp/auto it also needs drivetrain and odometry. */
    public static boolean ENABLED = true;

    // ================= Flywheel =================

    // ---- hardware ----
    /** Config name of flywheel motor A (its encoder is read). */
    public static String MOTOR_NAME = "flywheel";
    /** Reverse motor A's direction. */
    public static boolean MOTOR_REVERSED = false;
    /** Config name of the second flywheel motor. */
    public static String MOTOR_B_NAME = "flywheel2";          // PLACEHOLDER
    /** Reverse motor B so both motors push the wheel the same way for the same power. Check on the robot. */
    public static boolean MOTOR_B_REVERSED = true;            // PLACEHOLDER
    /** true = motors FLOAT (coast) at zero power; false = BRAKE. */
    public static boolean ZERO_POWER_FLOAT = true;

    // ---- sensing ----
    /** true = average both encoders (only if motor B's encoder is plugged in); false = motor A's encoder only. */
    public static boolean VELOCITY_FROM_BOTH = false;         // PLACEHOLDER
    /** Encoder ticks per flywheel revolution (include any gearing). */
    public static double TICKS_PER_REV = 28;

    // ---- limits / tolerance ----
    /** Any nonzero target is raised to at least this (RPM). */
    public static double MIN_RPM = 2500;
    /** Flywheel counts as at speed when within this of the target (ticks/s). */
    public static double AT_TARGET_TOLERANCE = 50;

    // ================= FlywheelPIDF =================

    // ---- feedforward ----
    /** Volts to just overcome static friction. */
    public static double kS = 0.10;
    /** Volts per (tick/s) of target velocity. */
    public static double kV = 0.0043;
    /** Volts per (tick/s^2) of target acceleration. */
    public static double kA = 0.0005;

    // ---- feedback ----
    /** Volts per (tick/s) of error. */
    public static double kP = 0.005;
    /** Volts per (tick/s * s); leave 0 unless needed. */
    public static double kI = 0.0;
    /** Volts per (tick/s^2); usually 0 (velocity is noisy). */
    public static double kD = 0.0;
    /** Clamp on the integral term's voltage contribution (V). */
    public static double I_MAX_VOLTS = 2.0;

    // ---- voltage ----
    /** Used instead of the battery reading when that reading is missing (<= 1 V or NaN), volts. */
    public static double NOMINAL_VOLTAGE = 12.0;
}
