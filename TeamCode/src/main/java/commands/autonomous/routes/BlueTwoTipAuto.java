package commands.autonomous.routes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import commands.field.Alliance;

@Autonomous(name = "Blue Two Tip Auto", group = "Auto", preselectTeleOp = "Blue TeleOp")
public class BlueTwoTipAuto extends RouteAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected Routes.Routine routine() {
        return Routes.Routine.TWO_TIP;
    }
}
