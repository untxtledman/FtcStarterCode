package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.MecanumIMULocalizer;

public class Constants {
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {

                c.maxVelocityConstraint.set(28.0);


                c.brakeAggression.set(0.60);
                c.maxBrakingPower.set(0.35);


                Controller primaryTranslationalForward = Controller.proportional(0.14);
                Controller secondaryTranslationalForward = Controller.proportional(0.09);
                Controller primaryTranslationalLateral = Controller.proportional(0.22);
                Controller secondaryTranslationalLateral = Controller.proportional(0.16);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(3.0, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(3.0, primaryTranslationalLateral));


                c.coast.set(Controller.proportionalFeedforward(0.016));
                c.brake.set(Controller.proportionalFeedforward(0.013));


                c.headingFeedback.set(Controller.proportional(0.95));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.30, 0.0));

                c.linearBrakeCoefficients.set(Matrix.diag(0.015, 0.018));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0, 0.0));

                c.maxAchievableForwardVelocity.set(45.0);
                c.maxAchievableStrafeVelocity.set(45.0);
                c.naturalForwardDeceleration.set(55.0);
                c.naturalStrafeDeceleration.set(55.0);
            }
    );



    public static Follower create(HardwareMap h) {
        return new Follower(
                new MecanumIMULocalizer(h),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    // Replace with your own robots Drivetrain Configuration
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");
        c.frontRightName.set("frontRight");
        c.backLeftName.set("backLeft");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });
}