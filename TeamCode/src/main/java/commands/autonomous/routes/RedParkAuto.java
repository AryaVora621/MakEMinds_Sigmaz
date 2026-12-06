package commands.autonomous.routes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import commands.field.Alliance;

@Autonomous(name = "Red Park Auto", group = "Auto", preselectTeleOp = "Red TeleOp")
public class RedParkAuto extends RouteAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected Routes.Routine routine() {
        return Routes.Routine.PARK;
    }
}
