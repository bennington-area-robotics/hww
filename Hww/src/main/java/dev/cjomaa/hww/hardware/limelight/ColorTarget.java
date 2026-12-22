package dev.cjomaa.hww.hardware.limelight;

import androidx.annotation.NonNull;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import dev.cjomaa.hww.utilities.Pose;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.Locale;

/** A blob from a color pipeline. The 3D poses are only meaningful if the pipeline is set up for 3D. */
public final class ColorTarget extends LimelightTarget {
    private final LLResultTypes.ColorResult raw;

    ColorTarget(LLResultTypes.ColorResult raw) {
        super(raw.getTargetXDegrees(), raw.getTargetYDegrees(),
                raw.getTargetXDegreesNoCrosshair(), raw.getTargetYDegreesNoCrosshair(),
                raw.getTargetXPixels(), raw.getTargetYPixels(),
                raw.getTargetArea(), raw.getTargetCorners());
        this.raw = raw;
    }

    public LLResultTypes.ColorResult getRaw() {
        return raw;
    }

    public Pose getTargetPoseCameraSpace() {
        return requirePose(raw.getTargetPoseCameraSpace(), "targetPoseCameraSpace");
    }

    public Pose getTargetPoseRobotSpace() {
        return requirePose(raw.getTargetPoseRobotSpace(), "targetPoseRobotSpace");
    }

    public Pose getRobotPoseFieldSpace() {
        return requirePose(raw.getRobotPoseFieldSpace(), "robotPoseFieldSpace");
    }

    public Pose getRobotPoseTargetSpace() {
        return requirePose(raw.getRobotPoseTargetSpace(), "robotPoseTargetSpace");
    }

    public Pose getCameraPoseTargetSpace() {
        return requirePose(raw.getCameraPoseTargetSpace(), "cameraPoseTargetSpace");
    }

    private static Pose requirePose(Pose3D pose, String name) {
        if (pose == null) {
            throw new IllegalStateException("ColorTarget has no " + name
                    + "; check that the Limelight pipeline has 3D enabled.");
        }
        return Pose.from(pose);
    }

    @NonNull
    @Override
    public String toString() {
        return String.format(Locale.US, "ColorTarget{tx=%.2f ty=%.2f ta=%.2f}", getTx(), getTy(), getTa());
    }
}
