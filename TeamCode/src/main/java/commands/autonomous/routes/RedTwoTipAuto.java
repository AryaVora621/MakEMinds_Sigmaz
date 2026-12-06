package commands.autonomous.routes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import commands.field.Alliance;

@Autonomous(name = "Red Two Tip Auto", group = "Auto", preselectTeleOp = "Red TeleOp")
public class RedTwoTipAuto extends RouteAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected Routes.Routine routine() {
        return Routes.Routine.TWO_TIP;
    }
}
