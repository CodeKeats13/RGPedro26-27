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

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("DriveFL");
        c.frontRightName.set("DriveFR");
        c.backLeftName.set("DriveBL");
        c.backRightName.set("DriveBR");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("Pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-0.4196341206708292);
        c.yPodOffset.set(0.16538191968061794);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3883690527440882);
                Controller secondaryTranslationalForward = Controller.proportional(0.14349198757672774);
                Controller primaryTranslationalLateral = Controller.proportional(0.7319925618790695);
                Controller secondaryTranslationalLateral = Controller.proportional(0.2704516924128358);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01710400784751171));
                c.brake.set(Controller.proportionalFeedforward(0.014538406670384954));

                c.headingFeedback.set(Controller.proportional(6.853120778110372));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0713375573573995, 0.0039000628053766757));

                c.linearBrakeCoefficients.set(Matrix.diag(0.13147793996903787, 0.1002185758379845));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0010440155553113205, 9.154400753065082E-4));

                c.maxAchievableForwardVelocity.set(61.70517622848935);
                c.maxAchievableStrafeVelocity.set(46.91419247135796);
                c.naturalForwardDeceleration.set(27.242897961465832);
                c.naturalStrafeDeceleration.set(66.31687173918982);
            }
    );
}