package commands.autonomous.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.List;

import commands.field.Alliance;

public class RouteAutoStepTest {

    @Test
    public void everyStepRunsInANormalRun() {
        for (Routes.Kind kind : Routes.Kind.values()) {
            // TIPPED comes right after its successful SHOOT
            assertFalse(kind.name(), RouteAuto.skip(kind, false, false, kind == Routes.Kind.TIPPED));
        }
    }

    @Test
    public void outOfTimeSkipsDriving() {
        assertTrue(RouteAuto.skip(Routes.Kind.DRIVE, true, false, false));
        assertTrue(RouteAuto.skip(Routes.Kind.COLLECT, true, false, false));
        assertTrue(RouteAuto.skip(Routes.Kind.SHOOT, true, false, false));
    }

    @Test
    public void parkIsNeverSkipped() {
        assertFalse(RouteAuto.skip(Routes.Kind.PARK, true, false, false));
        assertFalse(RouteAuto.skip(Routes.Kind.PARK, false, true, false));
        assertFalse(RouteAuto.skip(Routes.Kind.PARK, true, true, false));
    }

    @Test
    public void tippedAfterASuccessfulShotRunsEvenOutOfTime() {
        assertFalse(RouteAuto.skip(Routes.Kind.TIPPED, true, false, true));
    }

    @Test
    public void tippedAfterAFailedShotIsSkipped() {
        assertTrue(RouteAuto.skip(Routes.Kind.TIPPED, false, true, false));
        assertTrue(RouteAuto.skip(Routes.Kind.TIPPED, true, true, false));
    }

    @Test
    public void tippedAfterASkippedShotIsSkipped() {
        assertTrue(RouteAuto.skip(Routes.Kind.SHOOT, true, false, false));
        assertTrue(RouteAuto.skip(Routes.Kind.TIPPED, true, false, false));
    }

    @Test
    public void everyTippedDirectlyFollowsAShot() {
        for (Routes.Routine routine : Routes.Routine.values()) {
            for (Alliance alliance : Alliance.values()) {
                List<Routes.Step> steps = Routes.build(routine, alliance);
                for (int i = 0; i < steps.size(); i++) {
                    if (steps.get(i).kind == Routes.Kind.TIPPED) {
                        assertEquals(routine + " " + alliance, Routes.Kind.SHOOT, steps.get(i - 1).kind);
                    }
                }
            }
        }
    }
}
