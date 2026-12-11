package commands.tuning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

public class TuningMathTest {

    @Test
    public void fitLineRecoversFeedforwardGains() {
        // volts = kS + kV * speed with kS = 0.4, kV = 0.0043
        double[] speed = {300, 700, 1100, 1500, 1900};
        double[] volts = new double[speed.length];
        for (int i = 0; i < speed.length; i++) volts[i] = 0.4 + 0.0043 * speed[i];
        TuningMath.Line l = TuningMath.fitLine(speed, volts);
        assertTrue(l.valid());
        assertEquals(0.0043, l.slope, 1e-9);
        assertEquals(0.4, l.intercept, 1e-9);
        assertEquals(1.0, l.r2, 1e-9);
        assertEquals(5, l.points);
    }

    @Test
    public void fitLineReportsAPoorFitAndRejectsBadInput() {
        TuningMath.Line noisy = TuningMath.fitLine(new double[]{1, 2, 3, 4}, new double[]{1, 5, 2, 6});
        assertTrue(noisy.valid());
        assertTrue(noisy.r2 < 0.9);
        assertFalse(TuningMath.fitLine(new double[]{5}, new double[]{2}).valid());            // one point
        assertFalse(TuningMath.fitLine(new double[]{5, 5, 5}, new double[]{1, 2, 3}).valid()); // same x
        // NaN points are skipped, not allowed to poison the fit
        TuningMath.Line l = TuningMath.fitLine(new double[]{0, Double.NaN, 2}, new double[]{1, 9, 5});
        assertEquals(2, l.points);
        assertEquals(2.0, l.slope, 1e-12);
        assertEquals(1.0, l.intercept, 1e-12);
    }

    @Test
    public void adjustAndStepTowardClamp() {
        assertEquals(0.45, TuningMath.adjust(0.4, true, false, 0.05, 0, 1), 1e-12);
        assertEquals(1.0, TuningMath.adjust(0.98, true, false, 0.05, 0, 1), 1e-12);
        assertEquals(0.0, TuningMath.adjust(0.02, false, true, 0.05, 0, 1), 1e-12);
        assertEquals(0.4, TuningMath.adjust(0.4, false, false, 0.05, 0, 1), 1e-12);
        assertEquals(5, TuningMath.stepToward(0, 10, 5), 0);
        assertEquals(10, TuningMath.stepToward(8, 10, 5), 0);
        assertEquals(3, TuningMath.stepToward(8, 0, 5), 0);
        assertEquals(8, TuningMath.stepToward(8, 0, 0), 0);
    }

    @Test
    public void wrapDegStaysInHalfOpenRange() {
        assertEquals(180, TuningMath.wrapDeg(180), 1e-12);
        assertEquals(180, TuningMath.wrapDeg(-180), 1e-12);
        assertEquals(-170, TuningMath.wrapDeg(190), 1e-12);
        assertEquals(10, TuningMath.wrapDeg(370), 1e-12);
        assertEquals(-10, TuningMath.wrapDeg(-370), 1e-12);
    }

    @Test
    public void podVerdictJudgesAPush() {
        assertEquals(TuningMath.PodVerdict.OK, TuningMath.podVerdict(24, 0.5, 6));
        assertEquals(TuningMath.PodVerdict.REVERSED, TuningMath.podVerdict(-24, 0.5, 6));
        assertEquals(TuningMath.PodVerdict.SWAPPED, TuningMath.podVerdict(1, 23, 6));
        assertEquals(TuningMath.PodVerdict.SWAPPED, TuningMath.podVerdict(1, -23, 6));
        assertEquals(TuningMath.PodVerdict.TOO_SHORT, TuningMath.podVerdict(2, 1, 6));
        assertEquals(TuningMath.PodVerdict.TOO_SHORT, TuningMath.podVerdict(Double.NaN, 30, 6));
    }

    @Test
    public void stepResponseMeasuresRiseOvershootAndDip() {
        TuningMath.StepResponse r = new TuningMath.StepResponse(50);
        r.update(0.0, 3000, 0);
        assertFalse(r.reached());
        r.update(0.5, 3000, 2000);
        r.update(1.0, 3000, 2960);          // within 50: reached at t = 1.0
        assertTrue(r.reached());
        assertEquals(1.0, r.riseTimeS(), 1e-12);
        r.update(1.1, 3000, 3120);          // 120 past the target
        r.update(1.2, 3000, 3010);
        assertEquals(120, r.overshoot(), 1e-9);
        r.update(2.0, 3000, 2700);          // a ball went through: 300 short
        assertEquals(300, r.dip(), 1e-9);
        r.clearExtremes();
        assertEquals(0, r.dip(), 0);
        assertEquals(0, r.overshoot(), 0);
        assertTrue("clearing the extremes keeps the step", r.reached());

        r.update(3.0, 4000, 3000);          // a new target starts a new step
        assertFalse(r.reached());
        assertTrue(Double.isNaN(r.riseTimeS()));
    }

    @Test
    public void stepResponseHandlesAStepDown() {
        TuningMath.StepResponse r = new TuningMath.StepResponse(50);
        r.update(0, 3000, 4000);
        r.update(1, 3000, 3020);
        assertTrue(r.reached());
        r.update(1.1, 3000, 2900);          // went 100 below on the way down = overshoot for a falling step
        assertEquals(100, r.overshoot(), 1e-9);
        assertEquals(0, r.dip(), 1e-9);
    }

    @Test
    public void tableIsPrintedNearestFirst() {
        List<TuningMath.TableRow> rows = new ArrayList<>();
        rows.add(new TuningMath.TableRow(96.4, 3700));
        rows.add(new TuningMath.TableRow(40.2, 2850));
        rows.add(new TuningMath.TableRow(70.0, 3200));
        assertEquals("{40, 70, 96}", TuningMath.tableLiteral(rows, true));
        assertEquals("{2850, 3200, 3700}", TuningMath.tableLiteral(rows, false));
        assertEquals("the caller's list keeps its order", 96.4, rows.get(0).distanceIn, 0);
        assertEquals("{}", TuningMath.tableLiteral(new ArrayList<>(), true));
    }
}
