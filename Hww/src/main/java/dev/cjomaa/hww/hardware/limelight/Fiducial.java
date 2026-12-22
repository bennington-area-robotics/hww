package dev.cjomaa.hww.hardware.limelight;

import androidx.annotation.NonNull;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import dev.cjomaa.hww.utilities.Pose;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.Locale;

/** An AprilTag from a fiducial pipeline. The 3D poses depend on how the pipeline and field map are set up on the Limelight. */
public final class Fiducial extends LimelightTarget {
    private final LLResultTypes.FiducialResult raw;

    Fiducial(LLResultTypes.FiducialResult raw) {
        super(raw.getTargetXDegrees(), raw.getTargetYDegrees(),
                raw.getTargetXDegreesNoCrosshair(), raw.getTargetYDegreesNoCrosshair(),
                raw.getTargetXPixels(), raw.getTargetYPixels(),
                raw.getTargetArea(), raw.getTargetCorners());
        this.raw = raw;
    }

    public LLResultTypes.FiducialResult getRaw() {
        return raw;
    }

    public int getId() {
        return raw.getFiducialId();
    }

    /** @return the tag family, as reported by the Limelight. */
    public String getFamily() {
        return raw.getFamily();
    }

    public double getSkew() {
        return raw.getSkew();
    }

    /** @return where the tag is relative to the camera. */
    public Pose getTargetPoseCameraSpace() {
        return requirePose(raw.getTargetPoseCameraSpace(), "targetPoseCameraSpace");
    }

    /** @return where the tag is relative to the robot, using the camera pose configured on the Limelight. */
    public Pose getTargetPoseRobotSpace() {
        return requirePose(raw.getTargetPoseRobotSpace(), "targetPoseRobotSpace");
    }

    /** @return the robot's field pose estimated from this tag alone. */
    public Pose getRobotPoseFieldSpace() {
        return requirePose(raw.getRobotPoseFieldSpace(), "robotPoseFieldSpace");
    }

    /** @return where the robot is relative to the tag. */
    public Pose getRobotPoseTargetSpace() {
        return requirePose(raw.getRobotPoseTargetSpace(), "robotPoseTargetSpace");
    }

    /** @return where the camera is relative to the tag. */
    public Pose getCameraPoseTargetSpace() {
        return requirePose(raw.getCameraPoseTargetSpace(), "cameraPoseTargetSpace");
    }

    private Pose requirePose(Pose3D pose, String name) {
        if (pose == null) {
            throw new IllegalStateException("Fiducial " + getId() + " has no " + name
                    + "; check the Limelight pipeline and field map.");
        }
        return Pose.from(pose);
    }

    @NonNull
    @Override
    public String toString() {
        return String.format(Locale.US, "Fiducial{id=%d tx=%.2f ty=%.2f ta=%.2f}", getId(), getTx(), getTy(), getTa());
    }
}
