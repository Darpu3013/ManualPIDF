package org.firstinspires.ftc.teamcode;

public class PIDFController {
    private double kP, kI, kD, kF;
    private double integralSum = 0;
    private double lastError = 0;
    private double lastTime = 0;

    public PIDFController(double kP, double kI, double kD, double kF){
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
        this.lastTime = System.nanoTime() / 1e9;
    }

    public double calculate(double target, double current) {

        double error = target - current;

        double currentTime = System.nanoTime() / 1e9;
        double dt = currentTime - lastTime;
        if (dt <= 0) dt = 1e-6;

        integralSum += error * dt;
        double derivative = (error - lastError) / dt;

        double minPower = 0.15;

        double output = (kP * error) + (kI * integralSum) + (kD * derivative) + (kF * target);

        if (output > 0 && output < minPower) {
            output = minPower;
        } else if (output < 0 && output > -minPower) {
            output = -minPower;
        }

        lastError = error;
        lastTime = currentTime;

        return Math.max(-1.0, Math.min(1.0, output));
        }

        public void reset() {

        integralSum = 0;
        lastError = 0;
        lastTime = System.nanoTime() / 1e9;
    }
}
