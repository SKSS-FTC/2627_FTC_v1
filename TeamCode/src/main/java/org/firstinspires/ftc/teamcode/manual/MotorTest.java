package org.firstinspires.ftc.teamcode.manual;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name="motor_test", group = "Test")
public class MotorTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotorEx rr = hardwareMap.get(DcMotorEx.class, "rr");

        telemetry.addData("Status", "Initialized. Press START to run motor 'w' at 1.0.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            rr.setPower(0.6);

            telemetry.addData("Status", "Motor 'w' at 1.0");
            telemetry.addData("Power", "%.2f", rr.getPower());
            telemetry.addData("Velocity (ticks/sec)", "%.1f", rr.getVelocity());
            telemetry.addData("Position (ticks)", rr.getCurrentPosition());
            telemetry.update();
        }

        rr.setPower(0);
    }
}