package org.firstinspires.ftc.teamcode.manual;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.concurrent.TimeUnit;

@TeleOp(name = "Aim Telemetry", group = "Vision")
public class AimTelemetryOpMode extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {

        AprilTagProcessor aprilTagProcessor = new AprilTagProcessor.Builder().build();

        VisionPortal visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTagProcessor)
                .build();

        telemetry.addLine("Ready. Press start.");
        telemetry.update();

        waitForStart();

        boolean cameraConfigured = false;

        while (opModeIsActive()) {

            if (!cameraConfigured &&
                    visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING) {

                ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
                GainControl gain = visionPortal.getCameraControl(GainControl.class);

                if (exposure != null && gain != null) {
                    exposure.setMode(ExposureControl.Mode.Manual);
                    exposure.setExposure(5, TimeUnit.MILLISECONDS);
                    gain.setGain(100);
                    cameraConfigured = true;
                }
            }

            List<AprilTagDetection> detections = aprilTagProcessor.getDetections();

            if (detections.isEmpty()) {
                telemetry.addLine("No AprilTags detected");
            } else {
                for (AprilTagDetection detection : detections) {

                    // --- Cluster detection (SDK 12.0+) ---
                    if (detection instanceof AprilTagClusterDetection) {
                        AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;

                        if (cluster.percentClusterFound < 50) {
                            telemetry.addLine("Cluster seen but unreliable");
                            continue;
                        }

                        double angle = cluster.ftcPose.bearing;
                        double range = cluster.ftcPose.range;
                        double elev  = cluster.ftcPose.elevation;
                        double horiz = range * Math.cos(Math.toRadians(elev));

                        telemetry.addLine("=== CLUSTER LOCKED ===");
                        telemetry.addLine(String.format("Name:       %s", cluster.metadata.name));
                        telemetry.addLine(String.format("Angle:      %.1f deg", angle));
                        telemetry.addLine(String.format("Range:      %.1f in",  range));
                        telemetry.addLine(String.format("Horiz Dist: %.1f in",  horiz));
                        telemetry.addLine(String.format("Elevation:  %.1f deg", elev));

                        // --- Single-tag detection (fallback) ---
                    } else if (detection instanceof AprilTagSingleDetection) {
                        AprilTagSingleDetection single = (AprilTagSingleDetection) detection;

                        double angle = single.ftcPose.bearing;
                        double range = single.ftcPose.range;
                        double elev  = single.ftcPose.elevation;
                        double horiz = range * Math.cos(Math.toRadians(elev));

                        telemetry.addLine("=== SINGLE TAG LOCKED ===");
                        telemetry.addLine(String.format("ID:         %d", single.id));
                        telemetry.addLine(String.format("Angle:      %.1f deg", angle));
                        telemetry.addLine(String.format("Range:      %.1f in",  range));
                        telemetry.addLine(String.format("Horiz Dist: %.1f in",  horiz));
                        telemetry.addLine(String.format("Elevation:  %.1f deg", elev));
                    }
                }
            }

            telemetry.update();
        }

        visionPortal.close();
    }
}