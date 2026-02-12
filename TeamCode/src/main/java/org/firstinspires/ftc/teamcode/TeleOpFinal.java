package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.Launcher;
import org.firstinspires.ftc.teamcode.mechanisms.LimelightHelper;

@TeleOp
public class TeleOpFinal extends LinearOpMode {

    // Hardware
    private DcMotorEx fl, fr, bl, br; // Mecanum drive motors
    private DcMotorEx flywheel, motor1, motor2; // Launcher motors
    private LimelightHelper limelight;
    private Launcher launcher;

    // Control variables
    private enum TargetGoal { BLUE, RED }
    private TargetGoal currentTarget = TargetGoal.BLUE;
    private boolean autoAimActive = false;
    private boolean flywheelSpinning = false;

    // Tuning parameters
    private double tuningCoefficient = 5.0;
    private double rotationSpeed = 0.5;
    private double alignmentTolerance = 2.0;
    private double velocityTolerance = 50.0;

    private ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {
        initializeHardware();

        telemetry.addLine("Left Stick - Drive");
        telemetry.addLine("Right Stick X - Rotate");
        telemetry.addLine("A - Toggle Auto-Aim");
        telemetry.addLine("B - Spin up flywheel");
        telemetry.addLine("X - Fire)");
        telemetry.addLine("Y - Toggle target (Blue/Red)");
        telemetry.addLine("Dpad Up/Down - Adjust tuning");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            limelight.updateResult();

            handleControls();

            if (autoAimActive) {
                performAutoAim();
            } else {
                manualDrive();
            }

            updateTelemetry();
        }

        limelight.stop();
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

    private void handleControls() {
        if (gamepad1.y) {
            currentTarget = (currentTarget == TargetGoal.BLUE) ? TargetGoal.RED : TargetGoal.BLUE;
            int targetTagId = (currentTarget == TargetGoal.BLUE) ? 20 : 24;
            limelight.setPipeline(targetTagId);
            sleep(100); // Debounce
        }

        // toggle auto-aim
        if (gamepad1.a) {
            autoAimActive = !autoAimActive;
            if (!autoAimActive) {
                stopDrive(); // stop robot when exiting auto-aim
            }
            sleep(100);
        }

        // spin flywheel
        if (gamepad1.b) {
            flywheelSpinning = !flywheelSpinning;
            if (!flywheelSpinning) {
                stopFlywheel();
            }
            sleep(100);
        }

        // confirms the shot is ready
        if (gamepad1.x && flywheelSpinning) {
            if (isReadyToFire()) {
                gamepad1.rumble(200);
            }
        }

        // adjust tuning coefficient
        if (gamepad1.dpad_up) {
            tuningCoefficient += 0.1;
            sleep(100);
        }
        if (gamepad1.dpad_down && tuningCoefficient > 0.1) {
            tuningCoefficient -= 0.1;
            sleep(100);
        }
    }

    private void performAutoAim() {
        // Check if we can see the target
        if (!limelight.hasTarget()) {
            // No target visible - stop and alert driver
            stopDrive();
            stopFlywheel();
            flywheelSpinning = false;
            return;
        }

        double targetAngle = limelight.getHorizontalAngle();

        if (Math.abs(targetAngle) > alignmentTolerance) {
            double rotationPower = Math.signum(targetAngle) * rotationSpeed;

            double proportionalGain = 0.03;
            rotationPower = targetAngle * proportionalGain;
            rotationPower = Math.max(-rotationSpeed, Math.min(rotationSpeed, rotationPower));

            rotate(rotationPower);
        } else {
            stopDrive();

            if (!flywheelSpinning) {
                flywheelSpinning = true;
            }
        }

        if (flywheelSpinning) {
            double distance = limelight.getDistanceToTarget();
            if (distance > 0) {
                double targetVelocity = launcher.getTargetLaunchVelocity(distance, tuningCoefficient);

                if (!Double.isNaN(targetVelocity)) {
                    flywheel.setVelocity(targetVelocity);
                    motor1.setVelocity(targetVelocity);
                    motor2.setVelocity(targetVelocity);
                } else {
                    stopFlywheel();
                    flywheelSpinning = false;
                }
            }
        }
    }

    private void manualDrive() {
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        double flPower = y + x + rx;
        double frPower = y - x - rx;
        double blPower = y - x + rx;
        double brPower = y + x - rx;

        double maxPower = Math.max(Math.max(Math.abs(flPower), Math.abs(frPower)),
                Math.max(Math.abs(blPower), Math.abs(brPower)));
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

        if (flywheelSpinning) {
            double distance = limelight.getDistanceToTarget();
            if (distance > 0) {
                double targetVelocity = launcher.getTargetLaunchVelocity(distance, tuningCoefficient);
                if (!Double.isNaN(targetVelocity)) {
                    flywheel.setVelocity(targetVelocity);
                    motor1.setVelocity(targetVelocity);
                    motor2.setVelocity(targetVelocity);
                }
            }
        } else {
            stopFlywheel();
        }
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

    private boolean isReadyToFire() {
        // check if robot is aligned and flywheel is at speed
        double targetAngle = limelight.getHorizontalAngle();
        boolean aligned = Math.abs(targetAngle) < alignmentTolerance;

        double distance = limelight.getDistanceToTarget();
        if (distance <= 0) return false;

        double targetVelocity = launcher.getTargetLaunchVelocity(distance, tuningCoefficient);
        if (Double.isNaN(targetVelocity)) return false;

        double currentVelocity = flywheel.getVelocity();
        boolean atSpeed = Math.abs(currentVelocity - targetVelocity) < velocityTolerance;

        return aligned && atSpeed && flywheelSpinning && limelight.hasTarget();
    }

    private void updateTelemetry() {
        telemetry.addData("Runtime", "%.1f sec", runtime.seconds());
        telemetry.addData("Target Goal", currentTarget);
        telemetry.addData("Auto-Aim", autoAimActive ? "Active" : "Manual");
        telemetry.addData("Flywheel", flywheelSpinning ? "Spinning" : "Stopped");
        telemetry.addLine();

        telemetry.addData("Target Visible", limelight.hasTarget() ? "YES" : "NO");

        if (limelight.hasTarget()) {
            double angle = limelight.getHorizontalAngle();
            double distance = limelight.getDistanceToTarget();

            telemetry.addData("Horizontal Angle", "%.2f°", angle);
            telemetry.addData("Distance to Goal", "%.2f m", distance);

            if (distance > 0) {
                double targetVelocity = launcher.getTargetLaunchVelocity(distance, tuningCoefficient);
                telemetry.addData("Target Velocity", "%.1f ticks/s", targetVelocity);
                telemetry.addData("Current Velocity", "%.1f ticks/s", flywheel.getVelocity());

                if (!Double.isNaN(targetVelocity)) {
                    double velocityError = Math.abs(flywheel.getVelocity() - targetVelocity);
                    telemetry.addData("Velocity Error", "%.1f ticks/s", velocityError);
                }
            }

            boolean aligned = Math.abs(angle) < alignmentTolerance;
            telemetry.addData("Aligned", aligned ? "Yes" : "No");
            telemetry.addData("Ready to Fire", isReadyToFire() ? "Yes" : "No");
        } else {
            telemetry.addLine("Cannot shoot - no AprilTag detected");
        }

        telemetry.addLine();
        telemetry.addData("Tuning Coefficient", "%.2f", tuningCoefficient);

        telemetry.update();
    }
}
