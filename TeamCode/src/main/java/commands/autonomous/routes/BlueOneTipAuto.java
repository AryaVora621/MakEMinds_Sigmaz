package commands.autonomous.routes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import commands.field.Alliance;

@Autonomous(name = "Blue One Tip Auto", group = "Auto", preselectTeleOp = "Blue TeleOp")
public class BlueOneTipAuto extends RouteAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected Routes.Routine routine() {
        return Routes.Routine.ONE_TIP;
    }
}
