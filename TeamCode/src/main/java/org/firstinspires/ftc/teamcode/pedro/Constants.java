package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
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
    public static Foresight algorithm() {
        ForesightConfig config = new ForesightConfig(c -> {
            // Set the twelve required values here (placeholders shown)
            c.headingDriveRatio.set(0.5);
            c.brakeAtEnd.set(true);
            c.translationalDeviationTolerance.set(2.5);
            c.headingDeviationTolerance.set(11.25);
            c.cosineScale.set(false);
            // ... plus the other required controller/velocity values
        });
        return new Foresight(config);
    }

    // Single entry point for building the Follower
    public static Follower createFollower(HardwareMap hardwareMap) {
        return new Follower(
                localizer(hardwareMap),
                drivetrain(hardwareMap),
                algorithm()
        );
    }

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