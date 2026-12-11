package commands.autonomous.routes;

import java.util.ArrayList;
import java.util.List;

import commands.field.Alliance;
import commands.field.FieldConstants;

/**
 * The autonomous routines as plain lists of steps (no hardware, no Pedro), so they can be unit tested.
 * {@link RouteAuto} runs them.
 *
 * A hive tips at about 8 balls and the robot holds 4. The routines ASSUME each tip happens after these loads:
 *   tip 1  the 4 preloaded balls (on top of what is already in the raised cell)
 *   tip 2  side pickup + far pickup
 *   tip 3  garden + balls left on the floor by the first tip
 * There is no sensor for a tip: the robot just switches to the other cell after the planned loads.
 *
 * This robot collects only with its intake (intake + transfer running while it drives through a pickup).
 */
public final class Routes {
    private Routes() {}

    public enum Routine { PARK, ONE_TIP, TWO_TIP, THREE_TIP }

    public enum Kind {
        /** Drive through the points. */
        DRIVE,
        /** Drive through the points with the intake and transfer running. */
        COLLECT,
        /** Turn to the aim heading, spin up and feed. */
        SHOOT,
        /** The hive is assumed to have tipped: aim at the other cell from now on. */
        TIPPED,
        /** Drive to the loading zone. Always the last step; also where the robot jumps when time runs short. */
        PARK
    }

    public static final class Step {
        public final Kind kind;
        /** {x, y, heading radians} points to drive through, already turned for the alliance. Empty for SHOOT and TIPPED. */
        public final List<double[]> points;

        Step(Kind kind, List<double[]> points) {
            this.kind = kind;
            this.points = points;
        }
    }

    /** True if the far-side cell is raised at the start of a match (CAD pose: red audience up, blue far up). */
    public static boolean farCellUpAtStart(Alliance alliance) {
        return alliance == Alliance.BLUE;
    }

    /** {x, y, degrees} written for red, as {x, y, radians} for the alliance. */
    public static double[] pose(Alliance alliance, double[] red) {
        double x = red[0], y = red[1], h = Math.toRadians(red[2]);
        if (alliance == Alliance.BLUE) {
            x = FieldConstants.FIELD_SIZE_IN - x;
            y = FieldConstants.FIELD_SIZE_IN - y;
            h += Math.PI;
        }
        return new double[]{x, y, Math.atan2(Math.sin(h), Math.cos(h))};
    }

    public static List<Step> build(Routine routine, Alliance alliance) {
        List<Step> s = new ArrayList<>();
        if (routine == Routine.PARK) {
            add(s, alliance, Kind.PARK, RouteTunables.PARK_VIA, RouteTunables.PARK);
            return s;
        }
        // ---- tip 1: move off the wall, face the audience cell and shoot the preload ----
        add(s, alliance, Kind.DRIVE, RouteTunables.SHOOT_START_VIA, RouteTunables.SHOOT_START);
        add(s, alliance, Kind.SHOOT);
        add(s, alliance, Kind.TIPPED);
        if (routine != Routine.ONE_TIP) {
            // ---- tip 2: far cell is up. Side pickup, then both far-side stops ----
            add(s, alliance, Kind.COLLECT, RouteTunables.SIDE_PICKUP);
            add(s, alliance, Kind.DRIVE, RouteTunables.SHOOT_FAR_A);
            add(s, alliance, Kind.SHOOT);
            add(s, alliance, Kind.COLLECT, RouteTunables.FAR_PICKUP);
            add(s, alliance, Kind.DRIVE, RouteTunables.SHOOT_FAR_B);
            add(s, alliance, Kind.SHOOT);
            add(s, alliance, Kind.TIPPED);
        }
        if (routine == Routine.THREE_TIP) {
            // ---- tip 3: audience cell is up again ----
            add(s, alliance, Kind.DRIVE, RouteTunables.GARDEN_VIA, RouteTunables.GARDEN_APPROACH);
            add(s, alliance, Kind.COLLECT, RouteTunables.GARDEN);
            add(s, alliance, Kind.DRIVE, RouteTunables.GARDEN_EXIT, RouteTunables.SHOOT_AUDIENCE_A);
            add(s, alliance, Kind.SHOOT);
            add(s, alliance, Kind.DRIVE, RouteTunables.SWEEP_APPROACH);
            add(s, alliance, Kind.COLLECT, RouteTunables.SWEEP);
            add(s, alliance, Kind.DRIVE, RouteTunables.SHOOT_AUDIENCE_B);
            add(s, alliance, Kind.SHOOT);
            add(s, alliance, Kind.TIPPED);
        }
        add(s, alliance, Kind.PARK, RouteTunables.PARK);
        return s;
    }

    /**
     * Where to drive for PARK from wherever the robot is (it may have been cut off by the clock), keeping its heading. Beside the hive,
     * it first moves straight out to x = 36 (red) so the run to the loading zone does not clip the hive.
     */
    public static List<double[]> parkPoints(Alliance alliance, Step park, double x, double y, double heading) {
        double redX = alliance == Alliance.BLUE ? FieldConstants.FIELD_SIZE_IN - x : x;
        double redY = alliance == Alliance.BLUE ? FieldConstants.FIELD_SIZE_IN - y : y;
        List<double[]> points = new ArrayList<>();
        if (redX > 38 && redY > 30 && redY < 109) {
            points.add(new double[]{alliance == Alliance.BLUE ? FieldConstants.FIELD_SIZE_IN - 36 : 36, y, heading});
        }
        // PARK_VIA is only for leaving the start wall
        for (double[] p : redX < 12 && redY < 85 ? park.points : park.points.subList(park.points.size() - 1, park.points.size())) {
            points.add(new double[]{p[0], p[1], heading});     // no turning on the way: the robot parks at the heading it has
        }
        return points;
    }

    private static void add(List<Step> steps, Alliance alliance, Kind kind, double[]... red) {
        List<double[]> points = new ArrayList<>();
        for (double[] p : red) {
            points.add(pose(alliance, p));
        }
        steps.add(new Step(kind, points));
    }
}
