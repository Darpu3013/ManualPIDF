package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Arm PIDF Test", group = "Test")
public class ArmPIDFTestOpMode extends LinearOpMode {
    DcMotor armMotor;
    PIDFController pid;
    double targetPosition = 0;

    public void runOpMode() {
        armMotor = hardwareMap.get(DcMotor.class, "armMotor");
        armMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        armMotor.setMode((DcMotor.RunMode.RUN_WITHOUT_ENCODER));

        pid = new PIDFController(0.016, 0.0001, 0.0014, 0);

        waitForStart();

        while (opModeIsActive()){
            if (gamepad1.dpad_up) {
                targetPosition += 10;
            }
             else if (gamepad1.dpad_down) {
                 targetPosition -= 10;
            }

             double currentPos = armMotor.getCurrentPosition();
             double power = pid.calculate(targetPosition, currentPos);
             power = Math.max(-1, Math.min(1, power));

             armMotor.setPower(power);

             telemetry.addData("Target Pos" , targetPosition);
             telemetry.addData("Current Pos", currentPos);
             telemetry.addData("Power" , power);
             telemetry.update();

        }
    }
}
