package org.firstinspires.ftc.teamcode.manual;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "drive", group = "TeleOP")
public class drive extends LinearOpMode {
    private DcMotor leftUp, rightUp, leftDown, rightDown;

    private final ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {

        leftUp    = hardwareMap.get(DcMotor.class, "leftUp");
        rightUp   = hardwareMap.get(DcMotor.class, "rightUp");
        leftDown  = hardwareMap.get(DcMotor.class, "leftDown");
        rightDown = hardwareMap.get(DcMotor.class, "rightDown");

        // Reverse one side so positive power drives forward on both sides
        leftUp.setDirection(DcMotor.Direction.REVERSE);
        leftDown.setDirection(DcMotor.Direction.REVERSE);

        // Brake when power is zero
        for (DcMotor m : new DcMotor[]{leftUp, rightUp, leftDown, rightDown}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addLine("Ready.");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {

            // --- Mecanum drive ---
            double y  = -gamepad1.left_stick_y;
            double x  =  gamepad1.left_stick_x;
            double rx =  gamepad1.right_stick_x;

            double leftFront  = y + x + rx;
            double rightFront = y - x - rx;
            double leftRear   = y - x + rx;
            double rightRear  = y + x - rx;

            double max = Math.max(Math.max(Math.abs(leftFront), Math.abs(rightFront)),
                    Math.max(Math.abs(leftRear),  Math.abs(rightRear)));
            if (max > 1.0) {
                leftFront  /= max;
                rightFront /= max;
                leftRear   /= max;
                rightRear  /= max;
            }

            leftUp.setPower(leftFront);
            rightUp.setPower(rightFront);
            leftDown.setPower(leftRear);
            rightDown.setPower(rightRear);

            // --- Telemetry ---
            telemetry.addData("Runtime", runtime.seconds());
            telemetry.update();
        }
    }
}
