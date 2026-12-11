package commands.subsystems.grouped_subsystems.shooter;

import commands.field.Alliance;
import commands.field.FieldConstants;
import commands.subsystems.flywheel.Flywheel;
import commands.subsystems.flywheel.FlywheelTunables;

/**
 * Aiming math for the shooter (no hardware). This is the PHYSICS layer: it turns the robot's pose and motion into
 * SETPOINTS (the field heading the chassis must face, and the flywheel RPM) for a FIXED launch elevation (the
 * robot has no hood). The shooter is fixed to the chassis, so the whole robot turns to aim.
 * The control layer (Flywheel's PIDF, and {@link AimAssist} or the Pedro follower for the chassis heading) then
 * makes the hardware follow those setpoints.
 *
 * Units: inches, seconds, heading in radians (Pedro frame: x right, y up, heading CCW-positive, 0 along +x).
 *
 * Pipeline (ShooterTunables.SHOT_SOURCE = PHYSICS):
 *  1. Latency compensation: pose += velocity * L, heading += omega * L.
 *  2. {@link ShotSolver}: exact ballistic solution to the raised cell's opening, including the robot's own
 *     velocity, so shooting while driving needs no iterative lead guess.
 *  3. Launch speed -> flywheel RPM (then calibrate with ShooterTunables.RPM_SCALE on the robot).
 *
 * ShooterTunables.SHOT_SOURCE = TABLE skips the physics and uses the measured distance table in {@link ShotTable} instead
 * (use it to compare, or when you have measured shots you trust more than the model).
 */
public class ShotAiming {
    public enum ShotSource { PHYSICS, TABLE }

    /** Result of one aiming solve. */
    public static class Solution {
        public boolean ok;              // false if the physics found no shot (see reason)
        public String reason = "";
        /**
         * True once aimHeadingRad / aimErrorDeg are usable. This is true even when ok is false: with no ballistic
         * solution the chassis can still turn toward the target (straight bearing), it just must not fire.
         */
        public boolean hasAim;
        public double aimHeadingRad;    // field direction of the shot; the chassis must face this
        public double aimErrorDeg;      // aimHeadingRad minus the robot heading, in (-180, 180]; + = turn counter-clockwise
        public double distanceIn;       // robot-to-target horizontal distance
        public double flightTimeS;
        public double launchSpeedInS;
        public double rpm;              // flywheel RPM for this shot
        public double launchElevDeg;    // launch elevation (fixed: ShooterTunables.FIXED_LAUNCH_ELEVATION_DEG)
        public double entryAngleDeg;    // descent angle at the target
        public boolean reachable;       // false if the RPM is outside what the flywheel can do, or the ball would arrive from behind
        public boolean compensating;    // robot was moving, so the shot includes the motion
        public boolean fromBehind;      // the ball would arrive from behind the cell opening, so it cannot score

        /**
         * True if the driver may shoot. PHYSICS never blocks a shot: ok / reachable are only advice there, so any
         * aim direction with a usable RPM will fire. TABLE needs ok and reachable.
         */
        public boolean canFire() {
            if (!hasAim || !(rpm > 0) || Double.isInfinite(rpm)) {
                return false;
            }
            return ShooterTunables.SHOT_SOURCE == ShotSource.PHYSICS || (ok && reachable);
        }

        /** Appends a note to reason (separated by "; "), never replacing an earlier one. */
        void addReason(String note) {
            reason = (reason == null || reason.isEmpty()) ? note : reason + "; " + note;
        }

        /** One short hardware-free status line: ok/reachable/fromBehind plus the reason. */
        public String statusText() {
            StringBuilder b = new StringBuilder();
            b.append(ok ? "ok" : "NO SHOT");
            b.append(reachable ? " reachable" : " UNREACHABLE");
            if (fromBehind) b.append(" from-behind");
            if (reason != null && !reason.isEmpty()) b.append(": ").append(reason);
            return b.toString();
        }
    }

    /**
     * @param x,y       robot pose (inches)
     * @param heading   robot heading (radians)
     * @param vx,vy     robot field-frame velocity (in/s)
     * @param omega     robot yaw rate (rad/s, CCW positive)
     * @param alliance  which hive to aim at
     * @param farCellUp true if the far-side cell of our hive is the raised one
     */
    public static Solution solve(double x, double y, double heading,
                                 double vx, double vy, double omega,
                                 Alliance alliance, boolean farCellUp) {
        Solution s = new Solution();
        double targetX = FieldConstants.aimX(alliance);
        double targetY = FieldConstants.aimY(farCellUp);

        if (ShooterTunables.USE_LATENCY_COMPENSATION) {
            x += vx * ShooterTunables.LATENCY_S;
            y += vy * ShooterTunables.LATENCY_S;
            heading += omega * ShooterTunables.LATENCY_S;
        }

        // Straight bearing to the target: always available, so the chassis can turn toward the hive even where
        // the physics has no shot. A ballistic solution (below) replaces it with the exact launch direction.
        double dx = targetX - x;
        double dy = targetY - y;
        setAim(s, Math.atan2(dy, dx), heading);

        if (ShooterTunables.SHOT_SOURCE == ShotSource.TABLE) {
            s.ok = true;
            s.distanceIn = Math.hypot(dx, dy);
            s.rpm = ShotTable.rpm(s.distanceIn);
            s.launchElevDeg = ShooterTunables.FIXED_LAUNCH_ELEVATION_DEG;
        } else {
            ShotSolver.Input in = new ShotSolver.Input();
            boolean moving = ShooterTunables.USE_SHOOT_ON_THE_MOVE && Math.hypot(vx, vy) >= ShooterTunables.MIN_MOVE_SPEED_IN_S;
            in.x = x;
            in.y = y;
            in.heading = s.aimHeadingRad;   // where the robot will face when it fires, so the exit offset lies on the shot line
            in.vx = moving ? vx : 0;
            in.vy = moving ? vy : 0;
            in.omega = moving ? omega : 0;
            in.pivotOffsetX = ShooterTunables.EXIT_FORWARD_IN;   // the ball leaves behind the robot centre
            in.pivotOffsetY = 0;
            in.exitHeight = ShooterTunables.EXIT_HEIGHT_IN;
            in.targetX = targetX;
            in.targetY = targetY;
            in.targetZ = FieldConstants.UP_OPENING_CENTER_Z_IN;
            in.allowRising = ShooterTunables.ALLOW_RISING_ARRIVAL;
            s.compensating = moving;

            // Fixed launch elevation (no hood): ShotSolver's HOOD_ANGLE mode solves for the launch speed.
            ShotSolver.Result r = ShotSolver.solve(in, ShotSolver.Mode.HOOD_ANGLE,
                    Math.toRadians(ShooterTunables.FIXED_LAUNCH_ELEVATION_DEG), ShotSolver.Arc.LOW);

            if (!r.ok) {
                s.ok = false;
                s.addReason(r.reason == null || r.reason.isEmpty() ? "no ballistic solution" : r.reason);
                s.distanceIn = r.distanceIn;
                s.reachable = false;
                s.rpm = ShotTable.rpm(s.distanceIn);   // no physics answer: spin at the table speed so it can still shoot
                return s;
            }
            s.ok = true;
            s.distanceIn = r.distanceIn;
            s.flightTimeS = r.flightTimeS;
            s.launchSpeedInS = r.launchSpeedInS;
            s.launchElevDeg = Math.toDegrees(r.elevationRad);
            s.entryAngleDeg = Math.toDegrees(r.entryAngleRad);
            setAim(s, r.azimuthRad, heading);
            s.rpm = speedToRpm(r.launchSpeedInS);

            // The ball must travel AGAINST the opening's outward normal to get in. Check the arrival velocity.
            double vgx = r.pivotVx + r.launchSpeedInS * Math.cos(r.elevationRad) * Math.cos(r.azimuthRad);
            double vgy = r.pivotVy + r.launchSpeedInS * Math.cos(r.elevationRad) * Math.sin(r.azimuthRad);
            double vz = r.launchSpeedInS * Math.sin(r.elevationRad) - ShotSolver.G_IN_S2 * r.flightTimeS;
            double[] n = FieldConstants.openingNormal(farCellUp);
            s.fromBehind = n[0] * vgx + n[1] * vgy + n[2] * vz >= 0;
            if (s.fromBehind) s.addReason("ball would arrive from behind the cell opening");
        }
        s.reachable = true;

        double maxRpm = Flywheel.maxRpm();
        boolean rpmTooHigh = s.rpm > maxRpm;
        if (rpmTooHigh) {
            s.addReason("rpm " + String.format("%.0f", s.rpm) + " above MAX_RPM " + String.format("%.0f", maxRpm));
        }
        if (!(s.rpm > 0) || Double.isInfinite(s.rpm)) {   // NaN / 0 / negative / infinite RPM can never be a shot
            s.addReason("rpm " + s.rpm + " is not a usable flywheel speed");
            s.reachable = false;
        }
        if (s.rpm > 0 && s.rpm < FlywheelTunables.MIN_RPM) {
            s.addReason("rpm " + String.format("%.0f", s.rpm) + " below Flywheel.MIN_RPM " + String.format("%.0f", FlywheelTunables.MIN_RPM)
                    + " (flywheel would overshoot the shot)");
            s.reachable = false;
        }
        if (rpmTooHigh || s.fromBehind) {
            s.reachable = false;
        }
        return s;
    }

    /** Stores the aim heading and the error from the robot heading; a non-finite heading leaves hasAim false. */
    private static void setAim(Solution s, double aimHeadingRad, double robotHeadingRad) {
        double err = Math.toDegrees(wrapRadians(aimHeadingRad - robotHeadingRad));
        if (Double.isNaN(err) || Double.isInfinite(err)) {
            s.hasAim = false;
            return;
        }
        s.aimHeadingRad = aimHeadingRad;
        s.aimErrorDeg = err;
        s.hasAim = true;
    }

    /** Ball launch speed (in/s) to flywheel RPM: 60 * v / (2 pi R * efficiency), times ShooterTunables.RPM_SCALE. */
    public static double speedToRpm(double speedInS) {
        return ShooterTunables.RPM_SCALE * 60.0 * speedInS / (2.0 * Math.PI * ShooterTunables.WHEEL_RADIUS_IN * ShooterTunables.TRANSFER_EFFICIENCY);
    }

    /** Wraps an angle in radians to (-pi, pi]. */
    public static double wrapRadians(double a) {
        return ShotSolver.wrap(a);
    }
}
