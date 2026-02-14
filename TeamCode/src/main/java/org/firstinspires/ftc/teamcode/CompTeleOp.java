package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

@TeleOp
public class CompTeleOp extends OpMode {
    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    private DcMotor motor1;
    private DcMotor motor2;
    private DcMotor flywheel;

    private Limelight3A limelight;

    private boolean motor1Enabled = false;
    private boolean motor2Enabled = false;
    private boolean flywheelEnabled = false;

    private double flywheelPower = 1.0;
    private double motorPower = 1.0;

    private static final double CENTERING_TOLERANCE = 2.0; // degrees
    private static final double ROTATION_GAIN = 0.02; // proportional gain for rotation
    private boolean isBlueAlliance = true;

    @Override
    public void init() {
        frontLeft = hardwareMap.get(DcMotor.class, "fl");
        frontRight = hardwareMap.get(DcMotor.class, "fr");
        backLeft = hardwareMap.get(DcMotor.class, "bl");
        backRight = hardwareMap.get(DcMotor.class, "br");

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        motor1 = hardwareMap.get(DcMotor.class, "motor1");
        motor2 = hardwareMap.get(DcMotor.class, "motor2");
        flywheel = hardwareMap.get(DcMotor.class, "flywheel");

        motor1.setDirection(DcMotor.Direction.REVERSE);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(isBlueAlliance ? 0 : 1); // Pipeline 0 for blue (ID20), Pipeline 1 for red (ID24)
        limelight.start();

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Alliance", isBlueAlliance ? "Blue" : "Red");
        telemetry.addData("Target AprilTag ID", isBlueAlliance ? "20" : "24");
        telemetry.update();
    }

    @Override
    public void loop() {
        handleMotorToggles();
        handlePowerAdjustment();
        updateMotorPowers();
        handleDriving();
        updateTelemetry();
    }

    private void handleMotorToggles() {
        if (gamepad1.bWasPressed()) {
            motor1Enabled = !motor1Enabled;
        }

        if (gamepad1.xWasPressed()) {
            motor2Enabled = !motor2Enabled;
        }

        if (gamepad1.aWasPressed()) {
            flywheelEnabled = !flywheelEnabled;
        }

        if(gamepad1.yWasPressed()) {
            flywheelPower = -flywheelPower;
            motorPower = -motorPower;
        }
    }

    private void handlePowerAdjustment() {
        if (gamepad1.dpadUpWasPressed()) {
            flywheelPower = Math.min(1.0, flywheelPower + 0.1);
        }

        if (gamepad1.dpadDownWasPressed()) {
            flywheelPower = Math.max(0.0, flywheelPower - 0.1);
        }
    }

    private void updateMotorPowers() {
        motor1.setPower(motor1Enabled ? motorPower : 0.0);
        motor2.setPower(motor2Enabled ? motorPower : 0.0);
        flywheel.setPower(flywheelEnabled ? flywheelPower : 0.0);
    }

    private void handleDriving() {
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x * 0.5;

        if (gamepad1.right_bumper) {
            double rotationCorrection = getAprilTagRotationCorrection();
            if (rotationCorrection != 0.0) {
                rx = rotationCorrection;
            }
        }

        double frontLeftPower = y + x + rx;
        double frontRightPower = y - x - rx;
        double backLeftPower = y - x + rx;
        double backRightPower = y + x - rx;

        double maxPower = Math.max(Math.abs(frontLeftPower),
                Math.max(Math.abs(frontRightPower),
                        Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))));
        // intake - m1
        // flywheel - a
        // intake - b
        // elevator rollers - x

        if (gamepad1.left_bumper) {
            frontLeftPower /= 2;
            frontRightPower /= 2;
            backLeftPower /= 2;
            backRightPower /= 2;
        } else {
            if (maxPower > 1.0) {
                frontLeftPower /= maxPower;
                frontRightPower /= maxPower;
                backLeftPower /= maxPower;
                backRightPower /= maxPower;
            }
        }

        frontLeft.setPower(frontLeftPower);
        frontRight.setPower(frontRightPower);
        backLeft.setPower(backLeftPower);
        backRight.setPower(backRightPower);
    }

    private double getAprilTagRotationCorrection() {
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            double tx = result.getTx();

            if (Math.abs(tx) <= CENTERING_TOLERANCE) {
                return 0.0;
            }
            return tx * ROTATION_GAIN;
        }

        return 0.0;
    }

    private void updateTelemetry() {
        telemetry.addData("Status", "Running");
        telemetry.addData("Alliance", isBlueAlliance ? "Blue" : "red");
        telemetry.addLine();

        telemetry.addData("Motor1 (X)", motor1Enabled ? "On" : "Off");
        telemetry.addData("Motor2 (Y)", motor2Enabled ? "On" : "Off");
        telemetry.addData("Flywheel (A)", flywheelEnabled ? "On" : "Off");
        telemetry.addData("Flywheel Power", "%.1f", flywheelPower);
        telemetry.addLine();

        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            telemetry.addData("AprilTag", "Detected");
            telemetry.addData("Horizontal Offset (tx)", "%.2f°", result.getTx());
            telemetry.addData("Centered", Math.abs(result.getTx()) <= CENTERING_TOLERANCE ? "True" : "False");
        } else {
            telemetry.addData("AprilTag", "Not Detected");
        }
        telemetry.addLine();

        telemetry.addData("RB", "Auto-Center");
        telemetry.update();
    }

    @Override
    public void stop() {
        limelight.stop();
    }
}