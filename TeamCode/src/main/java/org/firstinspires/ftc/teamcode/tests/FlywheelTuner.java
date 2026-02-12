package org.firstinspires.ftc.teamcode.tests;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp
public class FlywheelTuner extends LinearOpMode {
    private DcMotorEx flywheel;
    private double kP = 10.0;
    private double kI = 0.5;
    private double kD = 0.0;
    private double kF = 12.0;
    private double targetVelocity = 1000.0;


    @Override
    public void runOpMode() {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        /* Notes
         * P: How aggressively error is corrected.
         * I: Corrects persistent error over time. Should be small.
         * D: Dampens oscillation. Should be very small (could be 0). Might not be necessary.
         * F: Useful for counteracting predictable forces. If too high, will overshoot or become unstable.
         */


        telemetry.addLine("Controls:");
        telemetry.addLine("A - Toggle motor");
        telemetry.addLine("Dpad up/down - Adjust P");
        telemetry.addLine("Dpad left/right - Adjust I");
        telemetry.addLine("X/B - Adjust D");
        telemetry.addLine("Y - Adjust F");
        telemetry.addLine("Right Stick Y - Adjust target velocity");
        telemetry.update();


        /* Order to tune coefficient in:
         * f
         * p
         * i
         * d
         */


        waitForStart();


        boolean motorRunning = false;


        while (opModeIsActive()) {
            if (gamepad1.a) {
                motorRunning = !motorRunning;
                sleep(300);
            }


            if (gamepad1.dpad_up) kP += 0.5;
            if (gamepad1.dpad_down) kP -= 0.5;
            if (gamepad1.dpad_right) kI += 0.1;
            if (gamepad1.dpad_left) kI -= 0.1;
            if (gamepad1.x) kD += 0.1;
            if (gamepad1.b) kD -= 0.1;
            if (gamepad1.y) kF += 0.5;


            targetVelocity += -gamepad1.right_stick_y * 50;
            if (targetVelocity < 0) targetVelocity = 0;


            if (kP < 0) kP = 0;
            if (kI < 0) kI = 0;
            if (kD < 0) kD = 0;
            if (kF < 0) kF = 0;


            flywheel.setVelocityPIDFCoefficients(kP, kI, kD, kF);


            if (motorRunning) {
                flywheel.setVelocity(targetVelocity);
            } else {
                flywheel.setPower(0);
            }


            double currentVelocity = flywheel.getVelocity();
            double error = targetVelocity - currentVelocity;
            double errorPercent = (error / targetVelocity) * 100;


            telemetry.addData("Status", motorRunning ? "Running" : "Stopped");
            telemetry.addLine();
            telemetry.addData("P", "%.2f", kP);
            telemetry.addData("I", "%.2f", kI);
            telemetry.addData("D", "%.2f", kD);
            telemetry.addData("F", "%.2f", kF);
            telemetry.addLine();
            telemetry.addData("Target", "%.0f ticks/sec", targetVelocity);
            telemetry.addData("Current", "%.0f ticks/sec", currentVelocity);
            telemetry.addData("Error", "%.0f ticks/sec (%.1f%%)", error, errorPercent);


            if (Math.abs(errorPercent) < 2) {
                telemetry.addLine("Below 2");
            } else if (Math.abs(errorPercent) < 5) {
                telemetry.addLine("Below 5");
            } else {
                telemetry.addLine("Needs tuning");
            }


            telemetry.update();
            sleep(20);
        }
    }
}
