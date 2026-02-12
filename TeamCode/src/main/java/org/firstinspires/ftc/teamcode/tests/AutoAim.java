package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.mechanisms.Launcher;
import org.firstinspires.ftc.teamcode.mechanisms.LimelightHelper;

@TeleOp
public class AutoAim extends LinearOpMode {

    private DcMotorEx fl, fr, bl, br;
    private DcMotorEx flywheel, motor1, motor2;

    private LimelightHelper limelight;
    private Launcher launcher;

    private boolean targetBlue = true;
    private double tuningCoefficient = 5.0;

    private final double ANGLE_TOLERANCE = 3.0;
    private final double VELOCITY_TOLERANCE = 50.0;
    private final double ROTATION_GAIN = 0.04;

    @Override
    public void runOpMode() {
        initializeHardware();

        telemetry.addLine("Y - Switch blue/red goal");
        telemetry.addLine("Right Bumper - Auto-aim & shoot");
        telemetry.addLine("Dpad Up/Down - Adjust power");

        waitForStart();

        while (opModeIsActive()) {
            limelight.updateResult();

            if (gamepad1.y) {
                targetBlue = !targetBlue;
                int tagId = targetBlue ? 20 : 24;
                limelight.setPipeline(tagId);
                sleep(200);
            }

            if (gamepad1.dpad_up) {
                tuningCoefficient += 0.1;
                sleep(100);
            } else if (gamepad1.dpad_down && tuningCoefficient > 0.5) {
                tuningCoefficient -= 0.1;
                sleep(100);
            }

            if (gamepad1.right_bumper) {
                autoAimAndShoot();
            } else {
                manualDrive();
                stopFlywheel();
            }

            displayTelemetry();
        }

        limelight.stop();
    }

    private void autoAimAndShoot() {
        if (!limelight.hasTarget()) {
            stopDrive();
            stopFlywheel();
            return;
        }

        double horizontalAngle = limelight.getHorizontalAngle();
        double distance = limelight.getDistanceToTarget();

        if (distance <= 0) {
            stopDrive();
            stopFlywheel();
            return;
        }

        if (Math.abs(horizontalAngle) > ANGLE_TOLERANCE) {
            double rotationPower = horizontalAngle * ROTATION_GAIN;
            rotationPower = Math.max(-0.4, Math.min(0.4, rotationPower));
            rotate(rotationPower);
        } else {
            stopDrive();
        }

        double targetVelocity = launcher.getTargetLaunchVelocity(distance, tuningCoefficient);

        if (Double.isNaN(targetVelocity)) {
            stopFlywheel();
            return;
        }

        flywheel.setVelocity(targetVelocity);
        motor1.setVelocity(targetVelocity);
        motor2.setVelocity(targetVelocity);

        double currentVelocity = flywheel.getVelocity();
        boolean aligned = Math.abs(horizontalAngle) < ANGLE_TOLERANCE;
        boolean atSpeed = Math.abs(currentVelocity - targetVelocity) < VELOCITY_TOLERANCE;

        if (aligned && atSpeed) {
            gamepad1.rumble(100);
        }
    }

    private void manualDrive() {
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        double flPower = forward + strafe + rotate;
        double frPower = forward - strafe - rotate;
        double blPower = forward - strafe + rotate;
        double brPower = forward + strafe - rotate;

        double maxPower = Math.max(Math.abs(flPower), Math.abs(frPower));
        maxPower = Math.max(maxPower, Math.abs(blPower));
        maxPower = Math.max(maxPower, Math.abs(brPower));

        if (maxPower > 1.0) {
            flPower /= maxPower;
            frPower /= maxPower;
            blPower /= maxPower;
            brPower /= maxPower;
        }

        fl.setPower(flPower);
        fr.setPower(frPower);
        bl.setPower(blPower);
        br.setPower(brPower);
    }

    private void rotate(double power) {
        fl.setPower(power);
        fr.setPower(-power);
        bl.setPower(power);
        br.setPower(-power);
    }

    private void stopDrive() {
        fl.setPower(0);
        fr.setPower(0);
        bl.setPower(0);
        br.setPower(0);
    }

    private void stopFlywheel() {
        flywheel.setVelocity(0);
        motor1.setVelocity(0);
        motor2.setVelocity(0);
    }

    private void displayTelemetry() {
        telemetry.addData("Target", targetBlue ? "BLUE GOAL (20)" : "RED GOAL (24)");
        telemetry.addData("Mode", gamepad1.right_bumper ? "AUTO-AIM" : "Manual Drive");
        telemetry.addLine();

        boolean hasTarget = limelight.hasTarget();
        telemetry.addData("AprilTag Visible", hasTarget ? "✓ YES" : "✗ NO");

        if (hasTarget) {
            double angle = limelight.getHorizontalAngle();
            double distance = limelight.getDistanceToTarget();

            telemetry.addData("Angle to Target", "%.1f°", angle);
            telemetry.addData("Distance", "%.2f m", distance);

            if (distance > 0) {
                double targetVel = launcher.getTargetLaunchVelocity(distance, tuningCoefficient);
                double currentVel = flywheel.getVelocity();

                if (!Double.isNaN(targetVel)) {
                    telemetry.addData("Target Speed", "%.0f ticks/sec", targetVel);
                    telemetry.addData("Current Speed", "%.0f ticks/sec", currentVel);

                    boolean aligned = Math.abs(angle) < ANGLE_TOLERANCE;
                    boolean atSpeed = Math.abs(currentVel - targetVel) < VELOCITY_TOLERANCE;

                    telemetry.addData("Aligned", aligned ? "✓" : "✗");
                    telemetry.addData("At Speed", atSpeed ? "✓" : "✗");

                    if (aligned && atSpeed && gamepad1.right_bumper) {
                        telemetry.addLine();
                        telemetry.addLine(">>> READY TO FIRE! <<<");
                    }
                } else {
                    telemetry.addLine("Target unreachable at this distance!");
                }
            }
        } else {
            telemetry.addLine();
            telemetry.addLine("⚠ CANNOT SHOOT");
            telemetry.addLine("No AprilTag detected!");
        }

        telemetry.addLine();
        telemetry.addData("Tuning", "%.1f", tuningCoefficient);

        telemetry.update();
    }

    private void initializeHardware() {
        fl = hardwareMap.get(DcMotorEx.class, "fl");
        fr = hardwareMap.get(DcMotorEx.class, "fr");
        bl = hardwareMap.get(DcMotorEx.class, "bl");
        br = hardwareMap.get(DcMotorEx.class, "br");

        fr.setDirection(DcMotor.Direction.REVERSE);
        br.setDirection(DcMotor.Direction.REVERSE);

        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        motor1 = hardwareMap.get(DcMotorEx.class, "motor1");
        motor2 = hardwareMap.get(DcMotorEx.class, "motor2");

        motor1.setDirection(DcMotor.Direction.REVERSE);

        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        limelight = new LimelightHelper(hardwareMap, "limelight");
        launcher = new Launcher();
    }
}
