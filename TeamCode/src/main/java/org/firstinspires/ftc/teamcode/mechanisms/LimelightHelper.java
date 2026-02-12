package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.List;

public class LimelightHelper {
    private Limelight3A limelight;
    private LLResult lastResult;
    public static final int PIPELINE_BLUE_GOAL = 0; // AprilTag 20
    public static final int PIPELINE_RED_GOAL = 1; // AprilTag 24

    public LimelightHelper(HardwareMap hardwareMap, String deviceName) {
        limelight = hardwareMap.get(Limelight3A.class, deviceName);
        limelight.pipelineSwitch(PIPELINE_BLUE_GOAL);
        limelight.start();
    }

    public void setPipeline(int tagId) {
        if (tagId == 20) {
            limelight.pipelineSwitch(PIPELINE_BLUE_GOAL);
        } else if (tagId == 24) {
            limelight.pipelineSwitch(PIPELINE_RED_GOAL);
        }
    }

    public void updateResult() {
        lastResult = limelight.getLatestResult();
    }

    public boolean hasTarget() {
        if (lastResult == null) {
            return false;
        }
        return lastResult.isValid();
    }

    public double getHorizontalAngle() {
        if (!hasTarget()) {
            return 0.0;
        }
        return lastResult.getTx(); // tx is horizontal offset in degrees where 0 is center of camera's fov
    }

    public double getVerticalAngle() {
        if (!hasTarget()) {
            return 0.0;
        }
        return lastResult.getTy(); // ty is vertical offset in degrees where 0 is center of camera's fov
    }

    public double getDistanceToTarget() {
        if (!hasTarget()) {
            return -1.0;
        }

        Pose3D botpose = lastResult.getBotpose();

        if (botpose != null) {
            double x = botpose.getPosition().x;
            double y = botpose.getPosition().y;
            return Math.sqrt((x * x) + (y * y));
        }

        List<LLResultTypes.FiducialResult> fiducials = lastResult.getFiducialResults();
        if (fiducials != null && !fiducials.isEmpty()) {
            LLResultTypes.FiducialResult target = fiducials.get(0);
            double x = target.getTargetXDegrees();
            double y = target.getTargetYDegrees();

            double targetArea = target.getTargetArea();
            if (targetArea > 0) {
                return Math.sqrt(1.0 / targetArea) * 2.0;
            }
        }

        return -1.0;
    }

    public Pose3D getRobotPose() {
        if (!hasTarget()) {
            return null;
        }
        return lastResult.getBotpose();
    }

    public double getRobotX() {
        Pose3D pose = getRobotPose();
        if (pose == null) {
            return 0.0;
        }
        return pose.getPosition().x;
    }

    public double getRobotY() {
        Pose3D pose = getRobotPose();
        if (pose == null) {
            return 0.0;
        }
        return pose.getPosition().y;
    }

    public double getRobotHeading() {
        Pose3D pose = getRobotPose();
        if (pose == null) {
            return 0.0;
        }
        return Math.toDegrees(pose.getOrientation().getYaw());
    }

    public List<LLResultTypes.FiducialResult> getFiducials() {
        if (lastResult == null) {
            return null;
        }
        return lastResult.getFiducialResults();
    }

    public void stop() {
        limelight.stop();
    }
}
