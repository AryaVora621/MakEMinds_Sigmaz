package robot;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.List;
import java.util.Locale;

import commands.autonomous.AutoDrivebase;
import commands.field.Alliance;
import commands.field.FieldConstants;
import commands.subsystems.drivebase.Drivebase;
import commands.subsystems.flywheel.FlywheelTunables;
import commands.subsystems.gate.Gate;
import commands.subsystems.gate.GateTunables;
import commands.subsystems.grouped_subsystems.intake_transfer.IntakeTransfer;
import commands.subsystems.grouped_subsystems.shooter.AimAssist;
import commands.subsystems.grouped_subsystems.shooter.Shooter;
import commands.subsystems.grouped_subsystems.shooter.ShooterTunables;
import commands.subsystems.grouped_subsystems.shooter.ShotAiming;
import commands.subsystems.odom_pods.OdometryTunables;
import commands.subsystems.servo.AxonServoTunables;
import commands.teleop.TeleOpTunables;

/**
 * THE main robot file; both autonomous and teleop build the robot through it. Which subsystems exist is decided
 * by the ENABLED switch in each subsystem's Tunables file (see {@link Lineup}). A switched-off subsystem is never
 * constructed and its field here is null.
 *
 * Subsystems: drivetrain, odometry (Pinpoint + Pedro follower), intake + transfer, flywheel shooter, gate.
 * The shooter is fixed to the chassis: the robot aims by turning to face the shot ({@link #aimAssistTurn()} in
 * teleop, the follower's heading hold in autonomous).
 *
 * The drive motion profile is chosen in commands.autonomous.AutoDrivebase.
 *
 * Everything shares one pose source: the Pedro follower inside AutoDrivebase. The shooter reads the follower's
 * pose, velocity and yaw rate, so it keeps solving the shot while autonomous paths (profiled) or teleop driving
 * move the robot. Call {@link #update()} once per loop.
 */
public class Robot {
    /** Pose saved by {@link #stop()} (autonomous), so teleop can start where autonomous ended. */
    private static Pose savedPose = null;
    /** The saved autonomous pose this robot started from, or null if it did not start from one. */
    private Pose carriedPose;

    /** What was built. */
    public final Lineup lineup = Lineup.fromSettings();
    // Each of these is null when its subsystem is switched off.
    public final AutoDrivebase auto;        // odometry + Pedro follower
    public final Drivebase drivebase;
    public final IntakeTransfer intake;     // null only if intake AND transfer are off
    public final Shooter shooter;           // null if the flywheel is off
    public final Gate gate;

    private double filteredAccel;
    /** Loop timing for telemetry: last, smoothed average and worst loop time in ms. */
    private long lastLoopNanos = 0;
    private double loopMs = 0, loopAvgMs = 0, loopMaxMs = 0;
    private BufferedWriter shotLog;
    private boolean shotLogFailed;
    private boolean wasFeeding;
    /** Set by feedIfReady while feeding; update() closes the gate if a whole loop passed without it. */
    private boolean fedThisLoop;
    private long lastShotLogMs;
    private final StringBuilder missing = new StringBuilder();

    /** @param startPose where the robot starts (Pedro coordinates). */
    public Robot(HardwareMap hardwareMap, Pose startPose) {
        // Bulk reads: one hub transaction per loop instead of one per encoder/sensor read (Pedro and the flywheel
        // read often). AUTO clears the cache itself, so no manual clearing is needed.
        for (com.qualcomm.hardware.lynx.LynxModule hub : hardwareMap.getAll(com.qualcomm.hardware.lynx.LynxModule.class)) {
            hub.setBulkCachingMode(com.qualcomm.hardware.lynx.LynxModule.BulkCachingMode.AUTO);
        }
        auto = lineup.odometry ? new AutoDrivebase(hardwareMap, startPose) : null;
        drivebase = lineup.drivetrain ? new Drivebase(hardwareMap) : null;   // after the follower so its motor setup wins
        intake = lineup.intake || lineup.transfer ? new IntakeTransfer(hardwareMap, lineup.intake, lineup.transfer) : null;
        shooter = lineup.flywheel ? new Shooter(hardwareMap) : null;
        // The gate is fail-soft: a missing servo gives null plus a "missing" telemetry line.
        Gate g = null;
        if (lineup.gate) {
            try { g = new Gate(hardwareMap); } catch (RuntimeException e) { missing.append(" gate"); }
        }
        gate = g;
        selectCell(startPose);
    }

    /** With CELL_FROM_FIELD_SIDE on, points the target at the cell on the robot's side of the field. */
    private static void selectCell(Pose pose) {
        if (RobotTunables.CELL_FROM_FIELD_SIDE && pose != null) {
            RobotTunables.FAR_CELL_UP = farSide(pose.getY(), RobotTunables.FAR_CELL_UP,
                    RobotTunables.CELL_SIDE_HYSTERESIS_IN);
        }
    }

    /** Pure: true on the far half of the field; keeps the current choice near the middle or for a NaN y. */
    static boolean farSide(double y, boolean current, double hysteresisIn) {
        if (y > FieldConstants.HIVE_CENTER_Y_IN + hysteresisIn) {
            return true;
        }
        if (y < FieldConstants.HIVE_CENTER_Y_IN - hysteresisIn) {
            return false;
        }
        return current;
    }

    /**
     * Starts at the pose autonomous ended on, or at fallbackPose if none was saved. The saved pose is used
     * once: a second teleop run (robot moved by hand in between) starts from fallbackPose, not a stale pose.
     * An OpMode stopped during INIT never drove, so it must call {@link #returnCarriedPose()} to give it back.
     */
    public static Robot continuingFromAuto(HardwareMap hardwareMap, Pose fallbackPose) {
        Pose start = takeSavedPose();
        Robot robot = new Robot(hardwareMap, start != null ? start : fallbackPose);
        robot.carriedPose = start;
        return robot;
    }

    /** True if this robot started from the pose autonomous saved, false if it used a given or fallback pose. */
    public boolean startedFromAuto() {
        return carriedPose != null;
    }

    /**
     * Saves the autonomous pose this robot started from again, so the next teleop can use it. Call only when
     * the OpMode was stopped during INIT. Does nothing if the robot did not start from an autonomous pose.
     */
    public void returnCarriedPose() {
        restoreSavedPose(carriedPose);
    }

    /** Puts a pose taken by {@link #takeSavedPose()} back; null leaves the saved pose unchanged. */
    static void restoreSavedPose(Pose carried) {
        if (carried != null) {
            savedPose = carried;
        }
    }

    /** Returns the pose saved by autonomous (or null) and clears it. */
    static Pose takeSavedPose() {
        Pose p = savedPose;
        savedPose = null;
        return p;
    }

    /** Test seam: what {@link #stop()} would save. */
    static void setSavedPoseForTest(Pose p) {
        savedPose = finitePoseOrNull(p);
    }

    /** Call once per loop, in autonomous and teleop. */
    public void update() {
        long nowNanos = System.nanoTime();
        if (lastLoopNanos != 0) {
            loopMs = (nowNanos - lastLoopNanos) / 1e6;
            loopAvgMs = loopAvgMs == 0 ? loopMs : loopAvgMs + 0.05 * (loopMs - loopAvgMs);
            loopMaxMs = Math.max(loopMaxMs, loopMs);
        }
        lastLoopNanos = nowNanos;
        if (auto != null) {
            auto.update();

            double ax = auto.getAcceleration().getXComponent();
            double ay = auto.getAcceleration().getYComponent();
            filteredAccel = filterAccel(filteredAccel, ax, ay, RobotTunables.ACCEL_FILTER_ALPHA);
        }

        if (gate != null) {
            if (!fedThisLoop) {
                gate.close();   // also covers callers that simply stop calling feedIfReady (autonomous)
            }
            fedThisLoop = false;
            gate.update();
        }
        if (auto != null) {
            selectCell(auto.getPose());
        }
        if (shooter != null) {
            // Lineup guarantees odometry (auto) exists whenever the flywheel does.
            shooter.update(auto.getPose(), auto.getVelocity(), auto.getAngularVelocity(), RobotTunables.ALLIANCE, RobotTunables.FAR_CELL_UP);
        }
    }

    /** True when the shooter is ready (at speed, chassis aimed; see ShotAiming.Solution#canFire) and the robot is steady enough to fire accurately. */
    public boolean readyToFire() {
        if (shooter == null || !shooter.ready()) {
            return false;
        }
        return RobotTunables.FIRE_MAX_ACCEL_IN_S2 <= 0 || filteredAccel <= RobotTunables.FIRE_MAX_ACCEL_IN_S2;
    }

    /** Holds the gate open this loop whether or not the shot is ready. Call before feedIfReady, which then leaves it open. */
    public void forceGateOpen() {
        if (gate != null) {
            gate.open();
            fedThisLoop = true;
        }
    }

    /**
     * Feeds a ball (intake and transfer forward, gate open) while wantFire is held and the shot is ready.
     * Otherwise the gate is closed, so nothing reaches the flywheel before it is up to speed.
     *
     * @return true if it is feeding this loop; the caller should then not command the intake itself.
     */
    public boolean feedIfReady(boolean wantFire) {
        boolean feedingBefore = wasFeeding;
        wasFeeding = false;
        if (wantFire && intake != null && readyToFire()) {
            intake.feed();
            if (gate != null) {
                gate.open();
                fedThisLoop = true;
            }
            if (!feedingBefore && System.currentTimeMillis() - lastShotLogMs >= RobotTunables.SHOT_LOG_MIN_INTERVAL_MS) {
                lastShotLogMs = System.currentTimeMillis();
                logShot();   // one line per feed start (rising edge)
            }
            wasFeeding = true;
            return true;
        }
        if (gate != null && !fedThisLoop) {
            gate.close();
        }
        return false;
    }

    /**
     * TeleOp aim assist: the turn power (Drivebase convention, clockwise positive) that turns the chassis toward
     * the shot. Use it in place of the driver's turn stick while the aim button is held. 0 if there is no shooter
     * or no direction to aim in, so the caller can fall back to the stick.
     *
     * It works even where there is no shot (too close, unmeasured geometry): the robot still turns to face the
     * hive.
     */
    public double aimAssistTurn() {
        if (!canAim()) {
            return 0;
        }
        return AimAssist.turnCommand(shooter.getAimErrorDeg());
    }

    /** True if {@link #aimAssistTurn()} has a direction to turn toward. */
    public boolean canAim() {
        return shooter != null && shooter.hasAim();
    }

    /**
     * One step of the acceleration low-pass filter. A non-finite sample (or a non-finite previous value) is
     * not mixed in, so one bad follower reading cannot latch the filter at NaN/Infinity and block firing forever.
     */
    static double filterAccel(double previous, double ax, double ay, double alpha) {
        double sample = Math.hypot(ax, ay);
        if (Double.isNaN(sample) || Double.isInfinite(sample)) {
            return (Double.isNaN(previous) || Double.isInfinite(previous)) ? 0 : previous;
        }
        if (Double.isNaN(previous) || Double.isInfinite(previous)) {
            return sample;
        }
        return previous + alpha * (sample - previous);
    }

    /** Pose worth saving for teleop: null if missing or not finite (a NaN pose must not seed the next opmode). */
    static Pose finitePoseOrNull(Pose p) {
        if (p == null) {
            return null;
        }
        double[] v = {p.getX(), p.getY(), p.getHeading()};
        for (double d : v) {
            if (Double.isNaN(d) || Double.isInfinite(d)) {
                return null;
            }
        }
        return p;
    }

    /** Selects the alliance to shoot for. Robot reads ALLIANCE every loop, so this takes effect immediately. */
    public void setAlliance(Alliance alliance) {
        if (alliance != null) {
            RobotTunables.ALLIANCE = alliance;
        }
    }

    /** Flips which hive cell is raised (the aim target). Wire to an operator button; the hive is bistable. */
    public void toggleFarCellUp() {
        RobotTunables.FAR_CELL_UP = !RobotTunables.FAR_CELL_UP;
    }

    /** The hive cell currently targeted, for telemetry: "FAR" or "AUDIENCE". */
    public static String raisedCellName() {
        return RobotTunables.FAR_CELL_UP ? "FAR" : "AUDIENCE";
    }

    /** One line per unmeasured constant that is still at its default (for telemetry; testable). */
    public static List<String> placeholderWarnings() {
        Lineup on = Lineup.fromSettings();
        boolean aims = on.flywheel;
        List<String> w = new ArrayList<>();
        if (aims && ShooterTunables.EXIT_HEIGHT_IN == 12) w.add("ShooterTunables.EXIT_HEIGHT_IN (ball exit height)");
        if (aims && ShooterTunables.WHEEL_RADIUS_IN == 1.89) w.add("ShooterTunables.WHEEL_RADIUS_IN");
        if (aims && ShooterTunables.TRANSFER_EFFICIENCY == 0.45) w.add("ShooterTunables.TRANSFER_EFFICIENCY (calibrate)");
        if (aims && ShooterTunables.LATENCY_S == 0.05) w.add("ShooterTunables.LATENCY_S");
        if (aims && ShooterTunables.AIM_KP == 0.02 && ShooterTunables.AIM_MIN_POWER == 0.08) w.add("ShooterTunables.AIM_KP / AIM_MIN_POWER (Tune 09: Aim Assist)");
        if (on.odometry && OdometryTunables.PARALLEL_POD_OFFSET_IN == 0) w.add("OdometryTunables.PARALLEL_POD_OFFSET_IN");
        if (on.odometry && OdometryTunables.PERPENDICULAR_POD_OFFSET_IN == 0) w.add("OdometryTunables.PERPENDICULAR_POD_OFFSET_IN");
        if (aims && Arrays.equals(ShooterTunables.TABLE_DISTANCE_IN, new double[]{36, 108})
                && Arrays.equals(ShooterTunables.TABLE_RPM, new double[]{2800, 3800})) w.add("ShooterTunables.TABLE_* (Tune 10: Shot Table)");
        if (on.flywheel && FlywheelTunables.TICKS_PER_REV == 28) w.add("FlywheelTunables.TICKS_PER_REV (confirm)");
        if (on.flywheel && FlywheelTunables.kV == 0.0043 && FlywheelTunables.kS == 0.10) w.add("FlywheelTunables.kS / kV (Tune 04: Flywheel Feedforward)");
        if (TeleOpTunables.FALLBACK_X_IN == 72 && TeleOpTunables.FALLBACK_Y_IN == 12) w.add("TeleOpTunables.FALLBACK pose");
        if (on.gate && !AxonServoTunables.FEEDBACK_CALIBRATED) w.add("AxonServoTunables.FEEDBACK_CALIBRATED=false (gate feedback not trusted)");
        if (on.flywheel && HardwareNames.FLYWHEEL_B.equals("flywheel2") && FlywheelTunables.MOTOR_B_REVERSED) w.add("HardwareNames.FLYWHEEL_B / FlywheelTunables.MOTOR_B_REVERSED (Tune 03: Flywheel Direction)");
        if (on.gate && GateTunables.OPEN_DEG == 90 && GateTunables.CLOSED_DEG == 0) w.add("GateTunables.OPEN_DEG/CLOSED_DEG (Tune 06: Gate Zero)");
        return w;
    }

    /** Appends one CSV line for a feed that was just performed. Never throws; disables itself after one failure. */
    private void logShot() {
        if (!RobotTunables.SHOT_LOG_ENABLED || shotLogFailed || shooter == null) {
            return;
        }
        try {
            if (shotLog == null) {
                File dir = new File(AppUtil.FIRST_FOLDER, "shotlog");
                if (!dir.exists() && !dir.mkdirs() && !dir.exists()) {
                    throw new java.io.IOException("cannot create " + dir);
                }
                File f = new File(dir, "shots_" + new SimpleDateFormat("yyyyMMdd", Locale.US).format(new Date()) + ".csv");
                boolean header = !f.exists() || f.length() == 0;
                shotLog = new BufferedWriter(new FileWriter(f, true));
                if (header) {
                    shotLog.write("time_ms,x_in,y_in,heading_deg,distance_in,target_rpm,measured_rpm,launch_elev_deg,aim_error_deg,reachable,alliance\n");
                }
            }
            Pose p = auto.getPose();
            ShotAiming.Solution s = shooter.getSolution();
            shotLog.write(String.format(Locale.US, "%d,%.2f,%.2f,%.2f,%.2f,%.0f,%.0f,%.2f,%.2f,%b,%s\n",
                    System.currentTimeMillis(), p.getX(), p.getY(), Math.toDegrees(p.getHeading()), s.distanceIn,
                    s.rpm, shooter.getFlywheel().getRpm(), s.launchElevDeg, s.aimErrorDeg,
                    s.reachable, RobotTunables.ALLIANCE));
            shotLog.flush();
        } catch (Exception | LinkageError e) {
            shotLogFailed = true;
            closeShotLog();
        }
    }

    private void closeShotLog() {
        if (shotLog != null) {
            try {
                shotLog.close();
            } catch (Exception ignored) {
                // nothing more to do
            }
            shotLog = null;
        }
    }

    /** Filtered robot acceleration magnitude (in/s^2). */
    public double getFilteredAcceleration() {
        return filteredAccel;
    }

    /** Stops everything and remembers the pose for teleop. Call this at the end of autonomous. */
    public void stop() {
        stop(true);
    }

    /**
     * Stops everything. savePose = true (autonomous) remembers the pose for {@link #continuingFromAuto};
     * teleop passes false so a later teleop run does not silently start from where the previous one ended.
     */
    public void stop(boolean savePose) {
        if (savePose) {
            try { savedPose = auto == null ? null : finitePoseOrNull(auto.getPose()); } catch (RuntimeException e) { savedPose = null; }
        }
        closeShotLog();
        // Release the follower first so Pedro stops re-applying power after we zero the motors.
        if (auto != null) {
            try { auto.getFollower().breakFollowing(); } catch (RuntimeException ignored) { }
        }
        // Each subsystem stops independently so one failure cannot skip the others.
        if (drivebase != null) {
            try { drivebase.stop(); } catch (RuntimeException ignored) { }
        }
        if (intake != null) {
            try { intake.stop(); } catch (RuntimeException ignored) { }
        }
        if (shooter != null) {
            try { shooter.stop(); } catch (RuntimeException ignored) { }
        }
    }

    /** Adds the standard status lines to telemetry. */
    public void addTelemetry(Telemetry t) {
        t.addData("alliance", RobotTunables.ALLIANCE);
        t.addData("target cell", raisedCellName());
        t.addData("subsystems on", lineup.summary());
        for (String b : lineup.blocked) {
            t.addData("NOT RUNNING", b);
        }
        if (auto != null) {
            Pose p = auto.getPose();
            t.addData("drive profile", auto.getProfile().name());
            t.addData("pose (in, in, deg)", "%.1f, %.1f, %.1f", p.getX(), p.getY(), Math.toDegrees(p.getHeading()));
            t.addData("speed (in/s)", "%.1f", auto.getVelocity().getMagnitude());
            t.addData("accel filtered (in/s^2)", "%.1f", filteredAccel);
        } else {
            t.addLine("No odometry: no pose / speed shown");
        }
        if (drivebase != null) {
            double[] cmd = drivebase.getLastCommand();
            double[] wp = drivebase.getLastPowers();
            t.addData("drive cmd fwd / strafe / turn", "%.2f / %.2f / %.2f", cmd[0], cmd[1], cmd[2]);
            t.addData("wheel power FL / FR / BL / BR", "%.2f / %.2f / %.2f / %.2f", wp[0], wp[1], wp[2], wp[3]);
        }
        t.addData("loop ms (last / avg / max)", "%.1f / %.1f / %.1f", loopMs, loopAvgMs, loopMaxMs);
        if (auto != null && !Double.isNaN(auto.getProfile().referenceVelocity())) {
            t.addData("profile ref pos / vel / acc", "%.1f / %.1f / %.1f",
                    auto.getProfile().referencePosition(), auto.getProfile().referenceVelocity(),
                    auto.getProfile().referenceAcceleration());
        }
        if (shooter != null) {
            ShotAiming.Solution s = shooter.getSolution();
            t.addData("shot source", "%s (flywheel PIDF, chassis aims)", ShooterTunables.SHOT_SOURCE);
            t.addData("shot status", s.statusText());
            if (s.hasAim) {
                t.addData("AIM ERROR (deg, + = turn left)", "%.1f  %s", s.aimErrorDeg,
                        Shooter.isAimed(s.aimErrorDeg, ShooterTunables.HEADING_TOLERANCE_DEG) ? "FACING THE TARGET"
                                : "not aimed (tolerance " + ShooterTunables.HEADING_TOLERANCE_DEG + ")");
            }
            if (s.ok) {
                t.addData(ShooterTunables.SHOT_SOURCE + " setpoint", "dist %.1f in, flight %.2f s%s", s.distanceIn, s.flightTimeS,
                        s.compensating ? " (moving)" : "");
                t.addData("setpoint heading / launch elev / rpm", "%.1f deg / %.1f deg / %.0f",
                        Math.toDegrees(s.aimHeadingRad), s.launchElevDeg, s.rpm);
                t.addData("entry angle", "%.1f deg", s.entryAngleDeg);
                if (s.fromBehind) {
                    t.addData(s.canFire() ? "WARNING" : "BLOCKED",
                            "ball would arrive from behind the opening: move to the open side of the raised cell");
                }
            } else {
                t.addData("shot", "NO SOLUTION" + (s.canFire() ? " (shooting at table speed): " : ": ") + s.reason);
            }
            t.addData("flywheel rpm (target / measured)", "%.0f / %.0f%s", shooter.getFlywheel().getTargetRpm(),
                    shooter.getFlywheel().getRpm(), shooter.getFlywheel().isFaulted() ? "  RUN-AWAY GUARD" : "");
            t.addData("reachable / ready / fire-ok", "%b / %b / %b", s.reachable, shooter.ready(), readyToFire());
        }
        if (lineup.gate && !AxonServoTunables.FEEDBACK_CALIBRATED) {
            t.addLine("Axon feedback: UNCALIBRATED (using commanded angles)");
        }
        if (missing.length() > 0) {
            t.addData("missing", missing.toString().trim());
        }
        if (intake != null) {
            t.addData("intake + transfer", intake.isFeeding() ? "FEEDING" : intake.isReversing() ? "BACKWARD" : intake.isRunning() ? "forward" : "stopped");
        }
        if (gate != null) {
            t.addData("gate", "%s%s", gate.isOpen() ? "OPEN" : "CLOSED", gate.isStalled() ? " FAULTED (stalled)" : "");
        }
        if (RobotTunables.SHOW_PLACEHOLDER_WARNINGS) {
            List<String> warnings = placeholderWarnings();
            if (!warnings.isEmpty()) {
                t.addData("PLACEHOLDER WARNINGS", warnings.size() + " unmeasured constants at default");
                for (String w : warnings) {
                    t.addLine("  " + w);
                }
            }
        }
    }
}
