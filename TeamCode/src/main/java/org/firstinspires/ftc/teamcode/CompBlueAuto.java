package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous
public class CompBlueAuto extends LinearOpMode {
    private DcMotor fl;
    private DcMotor fr;
    private DcMotor bl;
    private DcMotor br;
    private DcMotor motor1;
    private DcMotor motor2;
    private DcMotor flywheel;
    private Limelight3A limelight;

    private ElapsedTime runtime = new ElapsedTime();

    static final double FORWARD_SPEED = 0.15;
    static final double INTAKE_POWER = 0.6;

    private static final double CENTERING_TOLERANCE = 2.0;
    private static final double ROTATION_GAIN = 0.02;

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

    @Override
    public void runOpMode() {
        fl = hardwareMap.get(DcMotor.class, "fl");
        fr = hardwareMap.get(DcMotor.class, "fr");
        bl = hardwareMap.get(DcMotor.class, "bl");
        br = hardwareMap.get(DcMotor.class, "br");
        motor1 = hardwareMap.get(DcMotor.class, "motor1");
        motor2 = hardwareMap.get(DcMotor.class, "motor2");
        flywheel = hardwareMap.get(DcMotor.class, "flywheel");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        fl.setDirection(DcMotor.Direction.REVERSE);
        bl.setDirection(DcMotor.Direction.REVERSE);
        motor1.setDirection(DcMotor.Direction.REVERSE);

        limelight.pipelineSwitch(0);
        limelight.start();

        waitForStart();

        fl.setPower(-FORWARD_SPEED);
        fr.setPower(-FORWARD_SPEED);
        bl.setPower(-FORWARD_SPEED);
        br.setPower(-FORWARD_SPEED);
        runtime.reset();
        while (opModeIsActive() && (runtime.seconds() < 2.7)) {
            telemetry.addData("Path", "Leg 1: %4.1f S Elapsed", runtime.seconds());
            telemetry.update();
        }

        flywheel.setPower(0.5);
        runtime.reset();
        while (opModeIsActive() && (runtime.seconds() < 7.0)) {
            double r = getAprilTagRotationCorrection();

            fl.setPower(r);
            fr.setPower(-r);
            bl.setPower(r);
            br.setPower(-r);

            telemetry.addData("Path", "Leg 2: %4.1f S Elapsed", runtime.seconds());
            telemetry.addData("Rotation Correction", r);
            telemetry.update();
        }

        fl.setPower(0);
        fr.setPower(0);
        bl.setPower(0);
        br.setPower(0);

        motor1.setPower(INTAKE_POWER);
        motor2.setPower(INTAKE_POWER);
        runtime.reset();
        while (opModeIsActive() && (runtime.seconds() < 1.0)) {
            telemetry.addData("Path", "Leg 3: %4.1f S Elapsed", runtime.seconds());
            telemetry.update();
        }

        motor1.setPower(0);
        motor2.setPower(0);
        runtime.reset();
        while (opModeIsActive() && (runtime.seconds() < 4.0)) {
            telemetry.addData("Path", "Leg 4: %4.1f S Elapsed", runtime.seconds());
            telemetry.update();
        }

        motor1.setPower(INTAKE_POWER);
        motor2.setPower(INTAKE_POWER);
        runtime.reset();
        while (opModeIsActive() && (runtime.seconds() < 1.0)) {
            telemetry.addData("Path", "Leg 5: %4.1f S Elapsed", runtime.seconds());
            telemetry.update();
        }

        motor1.setPower(0);
        motor2.setPower(0);
        runtime.reset();
        while (opModeIsActive() && (runtime.seconds() < 2.0)) {
            telemetry.addData("Path", "Leg 6: %4.1f S Elapsed", runtime.seconds());
            telemetry.update();
        }

        motor1.setPower(INTAKE_POWER);
        motor2.setPower(INTAKE_POWER);
        runtime.reset();
        while (opModeIsActive() && (runtime.seconds() < 1.0)) {
            telemetry.addData("Path", "Leg 7: %4.1f S Elapsed", runtime.seconds());
            telemetry.update();
        }

        motor1.setPower(0);
        motor2.setPower(0);
        flywheel.setPower(0);
        fl.setPower(-0.3);
        fr.setPower(0.3);
        bl.setPower(0.3);
        br.setPower(-0.3);
        runtime.reset();
        while (opModeIsActive() && (runtime.seconds() < 1.0)) {
            telemetry.addData("Path", "Leg 7: %4.1f S Elapsed", runtime.seconds());
            telemetry.update();
        }

        telemetry.addData("Path", "Complete");
        telemetry.update();
        sleep(1000);
    }
}