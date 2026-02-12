package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp
public class TeleOpSimple extends OpMode {
    private DcMotor fl;
    private DcMotor fr;
    private DcMotor bl;
    private DcMotor br;
    private DcMotor motor1;
    private DcMotor motor2;
    private DcMotor flywheel;

    private boolean flywheelOn = false;
    private boolean motor1On = false;
    private boolean motor2On = false;
    private double flywheelPower = 0.5;

    @Override
    public void init() {
        fl = hardwareMap.get(DcMotor.class, "fl");
        fr = hardwareMap.get(DcMotor.class, "fr");
        bl = hardwareMap.get(DcMotor.class, "bl");
        br = hardwareMap.get(DcMotor.class, "br");
        motor1 = hardwareMap.get(DcMotor.class, "motor1");
        motor2 = hardwareMap.get(DcMotor.class, "motor2");
        flywheel = hardwareMap.get(DcMotor.class, "flywheel");

        fl.setDirection(DcMotor.Direction.REVERSE);
        bl.setDirection(DcMotor.Direction.REVERSE);
        motor1.setDirection(DcMotor.Direction.REVERSE);

        fl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        telemetry.addLine("Simple Drive & Flywheel Test Ready");
        telemetry.update();
    }

    @Override
    public void loop() {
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

        if (gamepad1.aWasPressed()) {
            flywheelOn = !flywheelOn;
            try { Thread.sleep(200); } catch (InterruptedException e) {}
        }

        if (gamepad1.bWasPressed()) {
            motor1On = !motor1On;
            try { Thread.sleep(200); } catch (InterruptedException e) {}
        }

        if (gamepad1.xWasPressed()) {
            motor2On = !motor2On;
            try { Thread.sleep(200); } catch (InterruptedException e) {}
        }

        if (gamepad1.dpad_up) {
            flywheelPower += 0.05;
            if (flywheelPower > 1.0) flywheelPower = 1.0;
            try { Thread.sleep(100); } catch (InterruptedException e) {}
        }

        if (gamepad1.dpad_down) {
            flywheelPower -= 0.05;
            if (flywheelPower < 0.0) flywheelPower = 0.0;
            try { Thread.sleep(100); } catch (InterruptedException e) {}
        }

        if (motor1On) {
            motor1.setPower(1);
        } else {
            motor1.setPower(0);
        }

        if (motor2On) {
            motor2.setPower(1);
        } else {
            motor2.setPower(0);
        }

        if (flywheelOn) {
            flywheel.setPower(flywheelPower);
        } else {
            flywheel.setPower(0);
        }

        telemetry.addLine("Left Stick - Drive");
        telemetry.addLine("Right Stick X - Rotate");
        telemetry.addLine("A - Toggle flywheel");
        telemetry.addLine("Dpad Up/Down - Adjust power");
        telemetry.addLine();
        telemetry.addData("Flywheel Status", flywheelOn ? "On" : "Off");
        telemetry.addData("Flywheel Power", "%.2f", flywheelPower);
        telemetry.update();
    }
}
