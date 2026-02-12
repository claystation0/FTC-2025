package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.mechanisms.LimelightHelper;

@TeleOp
public class LimelightTestFMap extends LinearOpMode {
    private LimelightHelper limelight;

    @Override
    public void runOpMode() {
        limelight = new LimelightHelper(hardwareMap, "limelight");

        telemetry.addLine("Limelight Test Ready");
        telemetry.addLine("Press Y to switch pipelines");
        telemetry.update();

        waitForStart();

        boolean useBlue = true;

        while (opModeIsActive()) {
            limelight.updateResult();

            if (gamepad1.y) {
                useBlue = !useBlue;
                limelight.setPipeline(useBlue ? 20 : 24);
                sleep(200);
            }

            telemetry.addData("Pipeline", useBlue ? "Blue (20)" : "Red (24)");
            telemetry.addData("Has Target", limelight.hasTarget());

            if (limelight.hasTarget()) {
                telemetry.addData("Angle", "%.2f°", limelight.getHorizontalAngle());
                telemetry.addData("Distance", "%.2f m", limelight.getDistanceToTarget());
            }

            telemetry.update();
        }

        limelight.stop();
    }
}
