package commands.subsystems.flywheel;


/**
 * PIDF: V = kS*sgn(r) + kV*r + kA*r' + kP*e + kI*integral(e) + kD*de/dt, then power = V / battery voltage.
 * Characterize kS, kV, kA first, then tune kP. Gains and NOMINAL_VOLTAGE live in FlywheelTunables.
 */
public class FlywheelPIDF implements FlywheelController {

    private double integral;
    private double lastError;
    private double lastTarget;
    private boolean first = true;

    @Override
    public double calculate(double target, double velocity, double batteryVoltage, double dt) {
        if (target == 0) {
            reset();
            return 0;
        }
        double error = target - velocity;
        double targetRate = first ? 0 : (target - lastTarget) / dt;
        double errorRate = first ? 0 : (error - lastError) / dt;

        if (FlywheelTunables.kI != 0) {
            integral += error * dt;
            // fix: negative kI inverted the clamp bounds and pinned the integral; use |kI| (java-pedro deferred #13)
            double lim = FlywheelTunables.I_MAX_VOLTS / Math.abs(FlywheelTunables.kI);
            integral = Math.max(-lim, Math.min(lim, integral));
        } else {
            // No accumulation while kI is off, so raising it live does not apply a stored integral all at once.
            integral = 0;
        }

        double volts = FlywheelTunables.kS * Math.signum(target) + FlywheelTunables.kV * target + FlywheelTunables.kA * targetRate
                + FlywheelTunables.kP * error + FlywheelTunables.kI * integral + FlywheelTunables.kD * errorRate;

        lastError = error;
        lastTarget = target;
        first = false;
        // A 0 / NaN voltage read would give Infinity or NaN power; fall back to nominal 12 V.
        double v = batteryVoltage > 1 ? batteryVoltage : FlywheelTunables.NOMINAL_VOLTAGE;
        double power = volts / v;
        if (Double.isNaN(power)) return 0;
        return Math.max(-1, Math.min(1, power));
    }

    @Override
    public void reset() {
        integral = 0;
        lastError = 0;
        lastTarget = 0;
        first = true;
    }
}
