package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Motion with PIDF")
public class Motion extends LinearOpMode {

    private DriveTrain driveTrain;
    private PIDFController leftPID;
    private PIDFController rightPID;

    private double leftTarget = 0;
    private double rightTarget = 0;

    public void runOpMode() {

        driveTrain = new DriveTrain(hardwareMap);

        leftPID = new PIDFController(0.003, 0.0, 0.0002, 0.0);
        rightPID = new PIDFController(0.003, 0.0, 0.0002, 0.0);

        waitForStart();

        while (opModeIsActive()) {

            double leftJoystick = -gamepad1.left_stick_y;
            double rightJoystick = -gamepad1.right_stick_y;

            if (Math.abs(leftJoystick) > 0.05) {
                leftTarget += leftJoystick * 1.5;
            }

            if (Math.abs(rightJoystick) > 0.05) {
                rightTarget += rightJoystick * 1.5;
            }


            double leftCurrent = driveTrain.getLeftPosition();
            double rightCurrent = driveTrain.getRightPosition();

            double leftPower = leftPID.calculate(leftCurrent, leftTarget);
            double rightPower = rightPID.calculate(rightCurrent, rightTarget);

            driveTrain.setPower(leftPower, rightPower);


            telemetry.addData("Left Target", leftTarget);
            telemetry.addData("Right Target", rightTarget);
            telemetry.addData("Left Current", leftCurrent);
            telemetry.addData("Right Current", rightCurrent);
            telemetry.addData("Left Power", leftPower);
            telemetry.addData("Right Power", rightPower);
            telemetry.update();
        }
    }
}
