package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;

public class Constants {
    public static MecanumConfig driveConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set(RobotConstants.LEFT_FRONT_NAME);
                c.backLeftName.set(RobotConstants.LEFT_BACK_NAME);
                c.frontRightName.set(RobotConstants.RIGHT_FRONT_NAME);
                c.backRightName.set(RobotConstants.RIGHT_BACK_NAME);

                c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
            }
    );

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(RobotConstants.PINPOINT_X_OFFSET);
        c.yPodOffset.set(RobotConstants.PINPOINT_Y_OFFSET);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(RobotConstants.PINPOINT_OFFSET_UNIT);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3808505449381828);
                Controller secondaryTranslationalForward = Controller.proportional(0.1407140998406743);
                Controller primaryTranslationalLateral = Controller.proportional(0.8526775118737286);
                Controller secondaryTranslationalLateral = Controller.proportional(0.3150415566746072);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.015068835444185523));
                c.brake.set(Controller.proportionalFeedforward(0.012808510127557694));

                c.headingFeedback.set(Controller.proportional(6.4506433924900355));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05179321725855727, 0.005971045251024057));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07381501991676441, 0.05853086531264205));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0019179520665181858, 0.0018593837469299004));

                c.maxAchievableForwardVelocity.set(67.54754886613992);
                c.maxAchievableStrafeVelocity.set(49.59317236064843);
                c.naturalForwardDeceleration.set(37.65238563043013);
                c.naturalStrafeDeceleration.set(81.14397656793078);
            }
    );

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                new Mecanum(hardwareMap, Constants.driveConfig),
                new Foresight(Constants.foresightConfig)
        );
    }
}