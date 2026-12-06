package commands.autonomous.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

import commands.field.Alliance;
import commands.field.FieldConstants;
import commands.subsystems.turret.TurretTunables;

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
    public void tipCountsMatchTheNamesAndShotsAreOnTheOpenSide() {
        Routes.Routine[] routines = Routes.Routine.values();      // PARK, ONE, TWO, THREE: index = tips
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
                        double aimX = FieldConstants.aimX(a), aimY = FieldConstants.aimY(farUp);
                        // shoot from the open side of the raised cell, within turret and table range
                        assertTrue(routines[tips] + " " + a, farUp ? at[1] > aimY : at[1] < aimY);
                        double turn = Math.atan2(aimY - at[1], aimX - at[0]) - at[2];
                        double deg = Math.toDegrees(Math.atan2(Math.sin(turn), Math.cos(turn)));
                        assertTrue("turret " + deg, deg > TurretTunables.MIN_ANGLE_DEG && deg < TurretTunables.MAX_ANGLE_DEG);
                        double distance = Math.hypot(aimX - at[0], aimY - at[1]);
                        assertTrue("distance " + distance, distance >= 36 && distance <= 108);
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
