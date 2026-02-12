package org.firstinspires.ftc.teamcode.tests;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.mechanisms.Launcher;

@TeleOp
public class FlywheelTest extends LinearOpMode {
    private DcMotorEx flywheel;
    private DcMotorEx motor1;
    private DcMotorEx motor2;
    private Launcher launcher;
    private double testDistance = 2; //meters
    private boolean flywheelRunning = false;
    private double tuningCoefficient;


    @Override
    public void runOpMode() {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        motor1 = hardwareMap.get(DcMotorEx.class, "motor1");
        motor2 = hardwareMap.get(DcMotorEx.class, "motor2");
        tuningCoefficient = 5;
        launcher = new Launcher();


        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor1.setDirection(DcMotor.Direction.REVERSE);
        motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        telemetry.addLine("Controls:");
        telemetry.addLine("A - Toggle flywheel");
        telemetry.addLine("B - Increase error coefficient");
        telemetry.addLine("X - Decrease error coefficient");
        telemetry.addLine("Dpad up - Increase distance");
        telemetry.addLine("Dpad down - Decrease distance");

        telemetry.update();


        waitForStart();


        while (opModeIsActive()) {
            if (gamepad1.dpadUpWasPressed()) {
                testDistance += 0.1;
            }
            if (gamepad1.dpadDownWasPressed()) {
                if (testDistance >= 0.2) {
                    testDistance -= 0.1;
                }
            }
            if (gamepad1.bWasPressed()) {
                tuningCoefficient += 0.1;
            }
            if (gamepad1.xWasPressed()) {
                if (tuningCoefficient > 0) {
                    tuningCoefficient -= 0.1;
                }
            }
            if (gamepad1.aWasPressed()) {
                flywheelRunning = !flywheelRunning;
            }


            double targetTicksPerSecond = launcher.getTargetLaunchVelocity(testDistance, tuningCoefficient);


            if (flywheelRunning && !Double.isNaN(targetTicksPerSecond)) {
                flywheel.setVelocity(targetTicksPerSecond);
                motor1.setVelocity(targetTicksPerSecond);
                motor2.setVelocity(targetTicksPerSecond);
            } else {
                flywheel.setVelocity(0);
                motor1.setVelocity(0);
                motor2.setVelocity(0);
                flywheelRunning = false;
            }


            telemetry.addData("Status", flywheelRunning ? "Running" : "Stopped");
            telemetry.addData("Test Distance", "%.2f m", testDistance);
            telemetry.addData("Target Velocity", "%.1f", targetTicksPerSecond);
            telemetry.addData("Current Velocity", "%.1f ticks/sec", flywheel.getVelocity());
            telemetry.addData("Tuning Coefficient", "%.1f", tuningCoefficient);
            telemetry.addData("Target is NaN?", Double.isNaN(targetTicksPerSecond));


            if (Double.isNaN(targetTicksPerSecond)) {
                telemetry.addLine("Distance unreachable");
            } else {
                double velocityError = Math.abs(flywheel.getVelocity() - targetTicksPerSecond);
                telemetry.addData("Velocity Error", "%.1f ticks/sec", velocityError);
            }


            telemetry.update();
            idle();
        }
    }
}
