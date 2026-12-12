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


public class PedroConstants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("fl");
        c.frontRightName.set("fr");
        c.backLeftName.set("bl");
        c.backRightName.set("br");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(false);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(6.25);
        c.yPodOffset.set(-1.75);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
        c.resetMode.set(PinpointLocalizer.ResetMode.NONE);
    });

//    public static ForesightConfig foresightConfig = new ForesightConfig(
//            c -> {
//                Controller primaryTranslationalForward = Controller.proportional(0.14834408333578922);
//                Controller secondaryTranslationalForward = Controller.proportional(0.05480917496566455);
//                Controller primaryTranslationalLateral = Controller.proportional(0.24036192674287216);
//                Controller secondaryTranslationalLateral = Controller.proportional(0.08880730934252219);
//
//                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
//                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));
//
//                c.coast.set(Controller.proportionalFeedforward(0.017347000684982634));
//                c.brake.set(Controller.proportionalFeedforward(0.014744950582235239));
//
//                c.headingFeedback.set(Controller.proportional(2.389319030154636));
//                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.047210640313927264, 0.008781142738372076));
//
//                c.linearBrakeCoefficients.set(Matrix.diag(0.05196283723103406, 0.029863032875311012));
//                c.quadraticBrakeCoefficients.set(Matrix.diag(0.00215131399866314, 0.0024161977874688555));
//
//                c.maxAchievableForwardVelocity.set(63.5565827706338);
//                c.maxAchievableStrafeVelocity.set(54.31677723540298);
//                c.naturalForwardDeceleration.set(46.6085882047263);
//                c.naturalStrafeDeceleration.set(63.87047680592246);
//            }
//    );

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3151230737468184);
                Controller secondaryTranslationalForward = Controller.proportional(0.11642955550584104);
                Controller primaryTranslationalLateral = Controller.proportional(0.4778257758007882);
                Controller secondaryTranslationalLateral = Controller.proportional(0.17654385641851505);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.019290958355884073));
                c.brake.set(Controller.proportionalFeedforward(0.01639731460250146));

                c.headingFeedback.set(Controller.proportional(4.0));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.037284199961605376, 0.009765687689177405));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08028011460049321, 0.03946369859465666));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001790616825492536, 0.0029547893108515426));

                c.maxAchievableForwardVelocity.set(56.14931206048815);
                c.maxAchievableStrafeVelocity.set(43.29943539443719);
                c.naturalForwardDeceleration.set(41.220135386195764);
                c.naturalStrafeDeceleration.set(65.91821512486132);
            }
    );
}