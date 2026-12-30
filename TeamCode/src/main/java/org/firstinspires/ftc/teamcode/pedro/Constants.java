package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {

    // Localizer factory: returns your custom ExternalPoseLocalizer
    public static Localizer localizer(HardwareMap hardwareMap) {
        return new ExternalPoseLocalizer();
    }

    // Drivetrain factory: creates a Mecanum drivetrain from your config
    public static Drivetrain drivetrain(HardwareMap hardwareMap) {
        // The Drivetrain class wraps the MecanumConfig and hardware.
        // Replace this with the correct constructor for your Pedro version.
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    // Algorithm factory: returns the Foresight constants.
    // This is required by the Follower constructor.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.18352308662263364);
                Controller secondaryTranslationalForward = Controller.proportional(0.0678068766798735);
                Controller primaryTranslationalLateral = Controller.proportional(2.1215756991829293);
                Controller secondaryTranslationalLateral = Controller.proportional(0.783865531301344);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.020012122682620426));
                c.brake.set(Controller.proportionalFeedforward(0.017010304280227363));

                c.headingFeedback.set(Controller.proportional(2));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05220913531093209, 0.005799389818467411));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0034002692277810835, 0.09930686094087042));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.004047012319216259, 0.0024639417021602755));

                c.maxAchievableForwardVelocity.set(51.379990378917626);
                c.maxAchievableStrafeVelocity.set(43.30004045066207);
                c.naturalForwardDeceleration.set(35.36986424043256);
                c.naturalStrafeDeceleration.set(54.734637460347734);
            }
    );


    // Single entry point for building the Follower
    public static Follower create(HardwareMap h) {
        return new Follower(
                new ThreeWheelLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static ThreeWheelConfig localizerConfig = new ThreeWheelConfig(c -> {
        c.leftEncoderName.set("lf");
        c.rightEncoderName.set("rr");
        c.strafeEncoderName.set("lr");
        c.leftPodY.set(6.8268845646645);
        c.rightPodY.set(-7.750440696794543);
        c.strafePodX.set(0.0);
        c.forwardTicksToInches.set(0.0029298561285805447);
        c.strafeTicksToInches.set(0.0029298561285805447); // estimated = forward value
        c.turnTicksToRadians.set(0.0031443283237900677);
        c.leftEncoderDirection.set(Encoder.REVERSE);
        c.rightEncoderDirection.set(Encoder.FORWARD);
        c.strafeEncoderDirection.set(Encoder.REVERSE);
    });

    // Mecanum drivetrain configuration (unchanged from your version)
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftUp");
        c.frontRightName.set("rightUp");
        c.backLeftName.set("leftDown");
        c.backRightName.set("rightDown");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
}