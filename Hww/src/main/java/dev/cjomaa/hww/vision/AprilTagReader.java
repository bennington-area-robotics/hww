package dev.cjomaa.hww.vision;

import dev.cjomaa.hww.hardware.SmartCamera;
import dev.cjomaa.hww.utilities.Pose;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.stream.Collectors;

/**
 * Reads AprilTags from one webcam with the SDK's AprilTag processor. Building one starts a
 * VisionPortal on the camera, which HWW closes automatically when the opmode ends:
 * <pre>{@code
 * AprilTagReader tags = new AprilTagReader(hardware.camera("Webcam 1", cameraOnRobot));
 * for (Detection tag : tags.getDetections()) { ... }
 * }</pre>
 */
public class AprilTagReader implements AutoCloseable {
    private static final String PORTAL_OWNER = "AprilTagReader";

    private final SmartCamera camera;
    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;
    private boolean closed;

    public AprilTagReader(SmartCamera camera) {
        this.camera = Objects.requireNonNull(camera, "camera");
        this.aprilTag = new AprilTagProcessor.Builder()
                .setCameraPose(camera.getPosition(), camera.getAngles())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();
        this.visionPortal = new VisionPortal.Builder()
                .setCamera(camera.getRaw())
                .setCameraResolution(camera.getResolution())
                .addProcessor(aprilTag)
                .build();
        try {
            camera.registerPortal(PORTAL_OWNER, this::close);
        } catch (RuntimeException e) {
            visionPortal.close();
            throw e;
        }
    }

    /** @return the first available single-tag field pose in detection order, or an empty optional. */
    public Optional<Pose> getFirstPose() {
        return Detection.firstPose(getDetections());
    }

    public List<Detection> getDetections() {
        return aprilTag.getDetections().stream().map(Detection::new).collect(Collectors.toList());
    }

    /** @return whether the processor detects any april tags. */
    public boolean hasDetections() {
        return !aprilTag.getDetections().isEmpty();
    }

    @Override
    public void close() {
        if (closed) {
            return;
        }
        closed = true;
        try {
            visionPortal.close();
        } finally {
            camera.releasePortal(PORTAL_OWNER);
        }
    }
}
