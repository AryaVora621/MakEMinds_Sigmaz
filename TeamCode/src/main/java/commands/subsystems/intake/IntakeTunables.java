package commands.subsystems.intake;

/**
 * Intake settings.
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 * Fields are not final on purpose: some change while running and unit tests change some.
 */
public final class IntakeTunables {
    private IntakeTunables() {}

    /** ON/OFF SWITCH. false = never initialized: no hardware is looked up and nothing runs. */
    public static boolean ENABLED = true;


    // ---- hardware ----
    /**
     * True reverses the motor direction (default FORWARD). "Forward" must pull balls IN, the same way the transfer
     * moves them. Check with the "Tune 02: Intake + Transfer Direction" OpMode; it prints the value to put here.
     */
    public static boolean MOTOR_REVERSED = false;
    /** True = BRAKE when power is 0; false = FLOAT (default). */
    public static boolean ZERO_POWER_BRAKE = false;

    // ---- power ----
    /** Motor power used by forward()/backward(), fraction 0..1. */
    public static double POWER = 1.0;
}
