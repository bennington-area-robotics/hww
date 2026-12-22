package dev.cjomaa.hww.vision;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;
import dev.cjomaa.hww.utilities.Pose;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.Locale;
import java.util.Objects;
import java.util.Optional;

/** A single AprilTag or a cluster observed by an SDK webcam processor. */
public class Detection {
    private final AprilTagDetection tagDetection;

    public Detection(AprilTagDetection aprilTagDetection) {
        this.tagDetection = Objects.requireNonNull(aprilTagDetection);
    }

    /** @return the original SDK result, including the camera-relative {@code ftcPose} when available. */
    public AprilTagDetection getRaw() {
        return tagDetection;
    }

    /** @return whether the SDK combined observations into a named tag cluster. */
    public boolean isCluster() {
        return tagDetection instanceof AprilTagClusterDetection;
    }

    /** @return the cluster or tag name, or "Tag " followed by the ID for a tag without metadata. */
    public String getName() {
        if (isCluster()) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) tagDetection;
            return cluster.metadata != null && cluster.metadata.name != null ? cluster.metadata.name : "Cluster";
        }
        if (tagDetection instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection single = (AprilTagSingleDetection) tagDetection;
            return single.metadata != null && single.metadata.name != null ? single.metadata.name : "Tag " + single.id;
        }
        return "Tag";
    }

    /** @return the single tag's ID, or -1 for a cluster. Use {@link #getName()} to identify a cluster. */
    public int getId() {
        return tagDetection instanceof AprilTagSingleDetection ? ((AprilTagSingleDetection) tagDetection).id : -1;
    }

    /** @return whether a single tag has a robot pose. BIOBUZZ clusters move on the field. */
    public boolean hasFieldPose() {
        return !isCluster() && tagDetection.robotPose != null;
    }

    /**
     * HWW adds 180° to the SDK robot yaw. Verify this correction on the robot at a known field heading.
     * @return the robot's field pose in inches and degrees
     * @throws IllegalStateException if this is a cluster or the SDK provided no robot pose
     */
    public Pose getRobotPose() {
        if (!hasFieldPose()) {
            throw new IllegalStateException(getName() + " has no single-tag field pose.");
        }
        return Pose.from(tagDetection.robotPose).plusYaw(180);
    }

    static Optional<Pose> firstPose(List<Detection> detections) {
        return detections.stream().filter(Detection::hasFieldPose).findFirst().map(Detection::getRobotPose);
    }

    @Override
    public boolean equals(@Nullable Object obj) {
        if (this == obj)
            return true;
        if (!(obj instanceof Detection))
            return false;
        Detection other = (Detection) obj;
        if (isCluster() != other.isCluster())
            return false;
        return isCluster() ? Objects.equals(getName(), other.getName()) : getId() == other.getId();
    }

    @Override
    public int hashCode() {
        return isCluster() ? Objects.hashCode(getName()) : Integer.hashCode(getId());
    }

    @NonNull
    @Override
    public String toString() {
        if (!hasFieldPose()) {
            return getName();
        }
        Pose pose = getRobotPose();
        return String.format(Locale.ROOT, "(x:%.2f, y:%.2f) yaw:%.2f", pose.x(), pose.y(), pose.yaw());
    }
}
