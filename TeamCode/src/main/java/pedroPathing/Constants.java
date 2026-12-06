package pedroPathing;

import commands.autonomous.PathFollowingTunables;
import commands.subsystems.drivebase.DrivetrainTunables;
import commands.subsystems.odom_pods.OdometryTunables;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;


/**
 * Pedro Pathing setup. Motor names/directions come from DrivetrainTunables, the localizer from
 * OdometryTunables and the path constraints from PathFollowingTunables (one source of truth).
 * Only followerConstants (Pedro library defaults, filled in by Pedro tuning) is built here.
 *
 * The follower, braking and PIDF values are still LIBRARY DEFAULTS: run the Tuning OpMode
 * (forward/lateral velocity, zero-power acceleration, then PIDFs) before trusting the path following.
 * The motion profiles read the measured forward velocity (driveConstants.xVelocity) from here.
 */
public class Constants {
    public static FollowerConstants followerConstants = new FollowerConstants();

    public static MecanumConstants driveConstants = new MecanumConstants()
            .leftFrontMotorName(DrivetrainTunables.FRONT_LEFT_NAME)
            .leftRearMotorName(DrivetrainTunables.BACK_LEFT_NAME)
            .rightFrontMotorName(DrivetrainTunables.FRONT_RIGHT_NAME)
            .rightRearMotorName(DrivetrainTunables.BACK_RIGHT_NAME)
            .leftFrontMotorDirection(DrivetrainTunables.FRONT_LEFT_DIRECTION)
            .leftRearMotorDirection(DrivetrainTunables.BACK_LEFT_DIRECTION)
            .rightFrontMotorDirection(DrivetrainTunables.FRONT_RIGHT_DIRECTION)
            .rightRearMotorDirection(DrivetrainTunables.BACK_RIGHT_DIRECTION);

    public static PinpointConstants localizerConstants = new PinpointConstants()
            .hardwareMapName(OdometryTunables.HARDWARE_NAME)
            .distanceUnit(DistanceUnit.INCH)
            .forwardPodY(OdometryTunables.PARALLEL_POD_OFFSET_IN)
            .strafePodX(OdometryTunables.PERPENDICULAR_POD_OFFSET_IN)
            .encoderResolution(OdometryTunables.POD_TYPE)
            .forwardEncoderDirection(OdometryTunables.PARALLEL_POD_DIRECTION)
            .strafeEncoderDirection(OdometryTunables.PERPENDICULAR_POD_DIRECTION);

    public static PathConstraints pathConstraints = new PathConstraints(PathFollowingTunables.TVALUE_CONSTRAINT,
            PathFollowingTunables.TIMEOUT_CONSTRAINT_MS,
            PathFollowingTunables.BRAKING_STRENGTH,
            PathFollowingTunables.BRAKING_START);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .build();
    }
}
