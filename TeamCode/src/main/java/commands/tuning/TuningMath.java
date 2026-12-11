package commands.tuning;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Pure math used by the tuning OpModes. No FTC imports, so it is unit tested on a PC. */
public final class TuningMath {
    private TuningMath() {}

    /** Straight-line fit y = intercept + slope * x. */
    public static final class Line {
        public final double slope, intercept, r2;
        public final int points;

        Line(double slope, double intercept, double r2, int points) {
            this.slope = slope;
            this.intercept = intercept;
            this.r2 = r2;
            this.points = points;
        }

        /** False if there were too few points or they all had the same x. */
        public boolean valid() {
            return points >= 2 && !Double.isNaN(slope) && !Double.isNaN(intercept);
        }
    }

    /**
     * Least-squares line through the points. Points with a non-finite coordinate are skipped. Needs at least two
     * points with different x; otherwise the result is not valid() (slope and intercept NaN).
     * r2 is 1 for a perfect line (also when every y is the same).
     */
    public static Line fitLine(double[] x, double[] y) {
        int n = 0;
        double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
        int len = Math.min(x.length, y.length);
        for (int i = 0; i < len; i++) {
            if (!finite(x[i]) || !finite(y[i])) continue;
            n++;
            sx += x[i];
            sy += y[i];
            sxx += x[i] * x[i];
            sxy += x[i] * y[i];
            syy += y[i] * y[i];
        }
        double den = n * sxx - sx * sx;
        if (n < 2 || Math.abs(den) < 1e-12) {
            return new Line(Double.NaN, Double.NaN, Double.NaN, n);
        }
        double slope = (n * sxy - sx * sy) / den;
        double intercept = (sy - slope * sx) / n;
        double ssTot = syy - sy * sy / n;
        double ssRes = 0;
        for (int i = 0; i < len; i++) {
            if (!finite(x[i]) || !finite(y[i])) continue;
            double e = y[i] - (intercept + slope * x[i]);
            ssRes += e * e;
        }
        double r2 = ssTot < 1e-12 ? 1 : 1 - ssRes / ssTot;
        return new Line(slope, intercept, r2, n);
    }

    /** value + step (up) or - step (down), clamped to [lo, hi]. */
    public static double adjust(double value, boolean up, boolean down, double step, double lo, double hi) {
        if (up) value += step;
        if (down) value -= step;
        return clamp(value, lo, hi);
    }

    /** Moves current toward target by at most maxStep (maxStep <= 0 returns current). */
    public static double stepToward(double current, double target, double maxStep) {
        if (!(maxStep > 0)) return current;
        double d = target - current;
        return Math.abs(d) <= maxStep ? target : current + Math.signum(d) * maxStep;
    }

    public static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    /** Wraps degrees into (-180, 180]. */
    public static double wrapDeg(double deg) {
        double r = deg % 360.0;
        if (r > 180) r -= 360;
        if (r <= -180) r += 360;
        return r;
    }

    public static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    /**
     * Step-response tracker for a velocity controller: feed it (time, target, measured) every loop.
     * A new step starts whenever the target changes by more than the tolerance. It reports the time until the
     * measurement first came within tolerance of the target, the worst overshoot past the target after that, and
     * the worst dip below it after it had settled (the dip when a ball goes through).
     */
    public static final class StepResponse {
        private final double tolerance;
        private double target = Double.NaN;
        private double startS, startValue;
        private double riseS = Double.NaN;
        private double overshoot, dip;
        private boolean reached;

        public StepResponse(double tolerance) {
            this.tolerance = Math.abs(tolerance);
        }

        public void update(double nowS, double newTarget, double measured) {
            if (Double.isNaN(target) || Math.abs(newTarget - target) > tolerance) {
                target = newTarget;
                startS = nowS;
                startValue = measured;
                riseS = Double.NaN;
                overshoot = 0;
                dip = 0;
                reached = false;
            }
            if (!reached) {
                if (Math.abs(target - measured) <= tolerance) {
                    reached = true;
                    riseS = nowS - startS;
                }
                return;
            }
            boolean rising = target >= startValue;
            double past = rising ? measured - target : target - measured;     // beyond the target
            double short_ = -past;                                             // back on the starting side
            overshoot = Math.max(overshoot, past);
            dip = Math.max(dip, short_);
        }

        /** Seconds from the step until first within tolerance; NaN if not reached yet. */
        public double riseTimeS() { return riseS; }

        /** Largest distance past the target after reaching it (same units as the measurement); 0 if none. */
        public double overshoot() { return overshoot; }

        /** Largest distance fallen back short of the target after reaching it; 0 if none. */
        public double dip() { return dip; }

        public boolean reached() { return reached; }

        /** Forgets the dip and overshoot (e.g. before feeding a ball) but keeps the step. */
        public void clearExtremes() {
            overshoot = 0;
            dip = 0;
        }
    }

    /** What a hand-push test says about one odometry pod. */
    public enum PodVerdict {
        /** Moved the expected way. */
        OK,
        /** Moved the opposite way: flip that pod's encoder direction. */
        REVERSED,
        /** The OTHER axis moved instead: the two pods are plugged into each other's ports. */
        SWAPPED,
        /** Not moved far enough to judge. */
        TOO_SHORT
    }

    /**
     * Judges one push of the robot. along = change on the axis that should have grown (x for a forward push, y
     * for a push to the left), across = change on the other axis, both in inches.
     *
     * @param minIn the push must move at least this far on some axis to be judged
     */
    public static PodVerdict podVerdict(double along, double across, double minIn) {
        if (!finite(along) || !finite(across) || Math.max(Math.abs(along), Math.abs(across)) < minIn) {
            return PodVerdict.TOO_SHORT;
        }
        if (Math.abs(across) > Math.abs(along)) {
            return PodVerdict.SWAPPED;
        }
        return along > 0 ? PodVerdict.OK : PodVerdict.REVERSED;
    }

    /** One measured shot: distance to the target and the flywheel RPM that scored from there. */
    public static final class TableRow {
        public final double distanceIn, rpm;

        public TableRow(double distanceIn, double rpm) {
            this.distanceIn = distanceIn;
            this.rpm = rpm;
        }
    }

    /** The rows sorted nearest first (the order ShooterTunables.TABLE_* needs). The input list is not changed. */
    public static List<TableRow> sortedByDistance(List<TableRow> rows) {
        List<TableRow> out = new ArrayList<>(rows);
        for (int i = 1; i < out.size(); i++) {              // insertion sort: tiny lists, no Comparator needed
            TableRow r = out.get(i);
            int j = i - 1;
            while (j >= 0 && out.get(j).distanceIn > r.distanceIn) {
                out.set(j + 1, out.get(j));
                j--;
            }
            out.set(j + 1, r);
        }
        return out;
    }

    /** "{36, 72, 108}" for the distances (distances = true) or the RPMs of the rows, nearest first. */
    public static String tableLiteral(List<TableRow> rows, boolean distances) {
        StringBuilder b = new StringBuilder("{");
        List<TableRow> sorted = sortedByDistance(rows);
        for (int i = 0; i < sorted.size(); i++) {
            if (i > 0) b.append(", ");
            b.append(String.format(Locale.US, "%.0f", distances ? sorted.get(i).distanceIn : sorted.get(i).rpm));
        }
        return b.append("}").toString();
    }
}
