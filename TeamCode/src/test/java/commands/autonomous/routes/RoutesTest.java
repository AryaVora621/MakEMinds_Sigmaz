package commands.autonomous.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

import commands.field.Alliance;
import commands.field.FieldConstants;

public class RoutesTest {

    /** Every driven segment, starting from the start pose, as {x1, y1, x2, y2}. */
    private static List<double[]> segments(Routes.Routine routine, Alliance alliance) {
        List<double[]> out = new ArrayList<>();
        double[] from = Routes.pose(alliance, RouteTunables.START);
        for (Routes.Step s : Routes.build(routine, alliance)) {
            for (double[] to : s.points) {
                out.add(new double[]{from[0], from[1], to[0], to[1]});
                from = to;
            }
        }
        return out;
    }

    @Test
    public void everyRouteStaysInTheFieldAndClearOfTheHives() {
        double half = 7.4;                       // half of a 15 in robot
        for (Routes.Routine r : Routes.Routine.values()) {
            for (Alliance a : Alliance.values()) {
                for (double[] s : segments(r, a)) {
                    for (int i = 0; i <= 100; i++) {
                        double x = s[0] + i / 100.0 * (s[2] - s[0]), y = s[1] + i / 100.0 * (s[3] - s[1]);
                        String where = r + " " + a + " at " + x + ", " + y;
                        assertTrue("outside field: " + where, x >= half && x <= 144 - half && y >= half && y <= 144 - half);
                        for (double hive : new double[]{FieldConstants.RED_HIVE_X_IN, FieldConstants.BLUE_HIVE_X_IN}) {
                            boolean hit = Math.abs(x - hive) < 10 + half && y > 50 - half && y < 94 + half;
                            assertTrue("hits hive: " + where, !hit);
                        }
                        assertTrue("crosses to the other side: " + where, a == Alliance.RED ? x < 72 : x > 72);
                    }
                }
            }
        }
    }

    /** How far a square robot of this half-width reaches toward a wall when turned to this heading. */
    private static double reach(double half, double headingRad) {
        return half * (Math.abs(Math.cos(headingRad)) + Math.abs(Math.sin(headingRad)));
    }

    private static void assertCornersInside(String where, double x, double y, double headingRad) {
        double r = reach(7.4, headingRad);
        assertTrue("a corner is outside the field: " + where + " at " + x + ", " + y + " heading "
                        + Math.toDegrees(headingRad) + " deg (reach " + r + ")",
                x - r >= 0 && x + r <= 144 && y - r >= 0 && y + r <= 144);
    }

    /**
     * The robot turns while it drives (linear heading, the short way round, as RouteAuto asks Pedro for), so a
     * centre that is inside the field is not enough: the CORNERS must stay inside too, all the way along.
     */
    @Test
    public void cornersStayInsideTheFieldWhileTheRobotTurns() {
        for (Routes.Routine r : Routes.Routine.values()) {
            for (Alliance a : Alliance.values()) {
                double[] from = Routes.pose(a, RouteTunables.START);
                List<Routes.Step> steps = Routes.build(r, a);
                for (Routes.Step s : steps) {
                    List<double[]> points = s.kind == Routes.Kind.PARK
                            ? Routes.parkPoints(a, s, from[0], from[1], from[2]) : s.points;
                    for (double[] to : points) {
                        double turn = Math.atan2(Math.sin(to[2] - from[2]), Math.cos(to[2] - from[2]));
                        for (int i = 0; i <= 100; i++) {
                            double f = i / 100.0;
                            assertCornersInside(r + " " + a + " " + s.kind, from[0] + f * (to[0] - from[0]),
                                    from[1] + f * (to[1] - from[1]), from[2] + f * turn);
                        }
                        from = to;
                    }
                    if (s.kind == Routes.Kind.SHOOT) {
                        // the chassis turns on the spot to the solved aim: any heading must fit here
                        for (int deg = 0; deg < 360; deg += 5) {
                            assertCornersInside(r + " " + a + " turning at a shoot stop", from[0], from[1], Math.toRadians(deg));
                        }
                    }
                }
            }
        }
    }

    /** Cut off by the clock, the robot parks at whatever heading it has: the park spot must fit every heading. */
    @Test
    public void parkSpotFitsAnyHeading() {
        for (Alliance a : Alliance.values()) {
            double[] p = Routes.pose(a, RouteTunables.PARK);
            for (int deg = 0; deg < 360; deg += 5) {
                assertCornersInside(a + " park", p[0], p[1], Math.toRadians(deg));
            }
        }
    }

    @Test
    public void parkingFromAnywhereOnARouteStaysClearOfTheHives() {
        for (Routes.Routine r : Routes.Routine.values()) {
            for (Alliance a : Alliance.values()) {
                List<Routes.Step> steps = Routes.build(r, a);
                Routes.Step park = steps.get(steps.size() - 1);
                for (double[] s : segments(r, a)) {
                    for (int k = 0; k <= 20; k++) {
                        double x = s[0] + k / 20.0 * (s[2] - s[0]), y = s[1] + k / 20.0 * (s[3] - s[1]);
                        for (double[] to : Routes.parkPoints(a, park, x, y, 0)) {
                            for (int i = 0; i <= 50; i++) {
                                double px = x + i / 50.0 * (to[0] - x), py = y + i / 50.0 * (to[1] - y);
                                for (double hive : new double[]{FieldConstants.RED_HIVE_X_IN, FieldConstants.BLUE_HIVE_X_IN}) {
                                    boolean hit = Math.abs(px - hive) < 17.4 && py > 42.6 && py < 101.4;
                                    assertTrue(r + " " + a + " parking from " + x + ", " + y + " hits at " + px + ", " + py, !hit);
                                }
                            }
                            x = to[0];
                            y = to[1];
                        }
                    }
                }
            }
        }
    }

    @Test
    public void blueIsRedTurnedHalfWayRound() {
        double[] red = Routes.pose(Alliance.RED, RouteTunables.SHOOT_AUDIENCE_A);
        double[] blue = Routes.pose(Alliance.BLUE, RouteTunables.SHOOT_AUDIENCE_A);
        assertEquals(144 - red[0], blue[0], 1e-9);
        assertEquals(144 - red[1], blue[1], 1e-9);
        assertEquals(-1, Math.cos(blue[2] - red[2]), 1e-9);
    }

    @Test
    public void parkIsAlwaysLastAndInsideTheOwnLoadingZone() {
        for (Routes.Routine r : Routes.Routine.values()) {
            for (Alliance a : Alliance.values()) {
                List<Routes.Step> steps = Routes.build(r, a);
                Routes.Step last = steps.get(steps.size() - 1);
                assertEquals(Routes.Kind.PARK, last.kind);
                double[] p = last.points.get(last.points.size() - 1);
                double[] z = a == Alliance.RED ? FieldConstants.RED_LOADING_ZONE_IN : FieldConstants.BLUE_LOADING_ZONE_IN;
                assertTrue(p[0] - 7.5 < z[2] && p[0] + 7.5 > z[0] && p[1] > z[1] && p[1] < z[3]);
            }
        }
    }

    @Test
    public void tipCountsMatchTheNamesAndEveryShotFacesTheOpenSideOfTheRaisedCell() {
        Routes.Routine[] routines = Routes.Routine.values();      // PARK, ONE, TWO, THREE: index = tips
        double diagonalHalf = 7.4 * Math.sqrt(2);                 // a 15 in robot needs this much room to turn on the spot
        for (int tips = 0; tips < routines.length; tips++) {
            for (Alliance a : Alliance.values()) {
                boolean farUp = Routes.farCellUpAtStart(a);
                double[] at = Routes.pose(a, RouteTunables.START);
                int counted = 0;
                for (Routes.Step s : Routes.build(routines[tips], a)) {
                    if (!s.points.isEmpty()) {
                        at = s.points.get(s.points.size() - 1);
                    }
                    if (s.kind == Routes.Kind.SHOOT) {
                        String where = routines[tips] + " " + a + " at " + at[0] + ", " + at[1];
                        double aimX = FieldConstants.aimX(a), aimY = FieldConstants.aimY(farUp);
                        // shoot from the open side of the raised cell, within table range
                        assertTrue(where, farUp ? at[1] > aimY : at[1] < aimY);
                        double distance = Math.hypot(aimX - at[0], aimY - at[1]);
                        assertTrue("distance " + distance, distance >= 36 && distance <= 108);
                        // the shooter is fixed to the chassis: the stop must already face the target (a small final turn is fine)
                        double turn = Math.atan2(aimY - at[1], aimX - at[0]) - at[2];
                        double deg = Math.toDegrees(Math.atan2(Math.sin(turn), Math.cos(turn)));
                        assertTrue("stop does not face the target (off by " + deg + " deg): " + where, Math.abs(deg) < 5);
                        // and there must be room to turn on the spot without a corner hitting a wall
                        assertTrue("no room to turn: " + where, at[0] > diagonalHalf && at[0] < 144 - diagonalHalf
                                && at[1] > diagonalHalf && at[1] < 144 - diagonalHalf);
                    }
                    if (s.kind == Routes.Kind.TIPPED) {
                        farUp = !farUp;
                        counted++;
                    }
                }
                assertEquals(tips, counted);
            }
        }
    }
}
