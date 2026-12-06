package commands.autonomous.routes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import commands.field.Alliance;

@Autonomous(name = "Blue Three Tip Auto", group = "Auto", preselectTeleOp = "Blue TeleOp")
public class BlueThreeTipAuto extends RouteAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected Routes.Routine routine() {
        return Routes.Routine.THREE_TIP;
    }
}
