package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@Autonomous(name = "TankDrive Back and Forth", group = "PID")
public class TankDriveBackAndForth extends OpMode {

    private DcMotor leftMotor, rightMotor;

    private PIDFController drivePID;
    private PIDFController headingPID;

    private final double TARGET_DISTANCE_TICKS = 2800; // Adjust this for your robot
    private final double WHEEL_BASE_WIDTH_INCHES = 14.5;
    private final double TICKS_PER_INCH = 45;

    private boolean goingForward = true;
    private double segmentStartLeft = 0;
    private double segmentStartRight = 0;

    @Override
    public void init() {
        leftMotor = hardwareMap.get(DcMotor.class, "leftMotor");
        rightMotor = hardwareMap.get(DcMotor.class, "rightMotor");

        leftMotor.setDirection(DcMotor.Direction.FORWARD);
        rightMotor.setDirection(DcMotor.Direction.REVERSE);

        leftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        leftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        drivePID = new PIDFController(0.001, 0, 0, 0);
        headingPID = new PIDFController(0.1, 0, 0.001, 0);

        segmentStartLeft = leftMotor.getCurrentPosition();
        segmentStartRight = rightMotor.getCurrentPosition();
    }

    @Override
    public void loop() {
        double currentLeft = leftMotor.getCurrentPosition();
        double currentRight = rightMotor.getCurrentPosition();

        double deltaLeft = currentLeft - segmentStartLeft;
        double deltaRight = currentRight - segmentStartRight;
        double avgDelta = (deltaLeft + deltaRight) / 2.0;

        double leftInches = deltaLeft / TICKS_PER_INCH;
        double rightInches = deltaRight / TICKS_PER_INCH;
        double headingEstimate = (rightInches - leftInches) / WHEEL_BASE_WIDTH_INCHES;

        double targetTicks = goingForward ? TARGET_DISTANCE_TICKS : -TARGET_DISTANCE_TICKS;
        double drivePower = drivePID.calculate(targetTicks, avgDelta);
        double headingCorrection = headingPID.calculate(0, headingEstimate);

        double leftPower = clip(drivePower + headingCorrection, -1, 1);
        double rightPower = clip(drivePower - headingCorrection, -1, 1);

        leftMotor.setPower(leftPower);
        rightMotor.setPower(rightPower);

        // If close to the target, switch direction
        if (Math.abs(avgDelta - targetTicks) <= 10) {
            goingForward = !goingForward;
            drivePID.reset();
            headingPID.reset();
            segmentStartLeft = leftMotor.getCurrentPosition();
            segmentStartRight = rightMotor.getCurrentPosition();
        }

        telemetry.addData("Going Forward?", goingForward);
        telemetry.addData("Delta Left", deltaLeft);
        telemetry.addData("Delta Right", deltaRight);
        telemetry.addData("Avg Delta", avgDelta);
        telemetry.addData("Drive Power", drivePower);
        telemetry.addData("Heading Estimate (radians)", headingEstimate);
        telemetry.addData("Heading Correction", headingCorrection);
        telemetry.addData("Left Power", leftPower);
        telemetry.addData("Right Power", rightPower);
        telemetry.update();
    }

    private double clip(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }
}