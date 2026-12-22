package dev.cjomaa.hww.vision;

import dev.cjomaa.hww.hardware.SmartCamera;
import dev.cjomaa.hww.utilities.Pose;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.stream.Collectors;

/**
 * Reads AprilTags from several webcams at once, each with its own AprilTag processor and
 * VisionPortal. Disables live view automatically when a multi-portal view container is unavailable.
 */
public class MultiAprilTagReader implements AutoCloseable {
    private static final String PORTAL_OWNER = "MultiAprilTagReader";

    private final List<AprilTagProcessor> processors;
    private final List<VisionPortal> portals;
    private final List<Runnable> portalClosers;
    private boolean closed;

    public MultiAprilTagReader(List<SmartCamera> cameras) {
        Objects.requireNonNull(cameras, "cameras");
        List<SmartCamera> cameraList = new ArrayList<>(cameras.size());
        for (SmartCamera camera : cameras) {
            cameraList.add(Objects.requireNonNull(camera, "camera"));
        }
        processors = new ArrayList<>(cameraList.size());
        portals = new ArrayList<>(cameraList.size());
        portalClosers = new ArrayList<>(cameraList.size());
        int[] viewIds = cameraList.isEmpty() ? null
                : VisionPortal.makeMultiPortalView(cameraList.size(), VisionPortal.MultiPortalLayout.VERTICAL);

        try {
            for (int i = 0; i < cameraList.size(); i++) {
                SmartCamera camera = cameraList.get(i);
                Pose cameraPose = camera.getPose();
                CameraName camName = camera.getRaw();

                AprilTagProcessor processor = new AprilTagProcessor.Builder()
                        .setCameraPose(cameraPose.getPosition(), cameraPose.getAngles())
                        .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                        .build();
                processors.add(processor);

                VisionPortal.Builder builder = new VisionPortal.Builder()
                        .setCamera(camName)
                        .addProcessor(processor)
                        .setCameraResolution(camera.getResolution());
                if (viewIds != null && i < viewIds.length) {
                    builder.setLiveViewContainerId(viewIds[i]);
                } else {
                    builder.enableLiveView(false);
                }

                VisionPortal portal = builder.build();
                portals.add(portal);
                Runnable[] release = new Runnable[1];
                boolean[] portalClosed = new boolean[1];
                Runnable closer = () -> {
                    if (portalClosed[0]) {
                        return;
                    }
                    portalClosed[0] = true;
                    try {
                        portal.close();
                    } finally {
                        if (release[0] != null) {
                            release[0].run();
                        }
                    }
                };
                portalClosers.add(closer);
                release[0] = camera.registerPortal(PORTAL_OWNER, closer);
            }
        } catch (RuntimeException e) {
            close();
            throw e;
        }
    }

    public MultiAprilTagReader(SmartCamera... cameras) {
        this(Arrays.asList(Objects.requireNonNull(cameras, "cameras")));
    }

    public List<Detection> getAllUniqueDetections() {
        List<Detection> out = new ArrayList<>();
        for (int i = 0; i < processors.size(); i++) {
            out.addAll(getDetections(i));
        }

        return out.stream().distinct().collect(Collectors.toList());
    }

    /** @return the first available single-tag field pose in camera order, or an empty optional. */
    public Optional<Pose> getFirstPose() {
        for (int i = 0; i < processors.size(); i++) {
            Optional<Pose> pose = getFirstPose(i);
            if (pose.isPresent()) {
                return pose;
            }
        }
        return Optional.empty();
    }

    /** @return the first single-tag field pose for this camera, or an empty optional for no pose or invalid index. */
    public Optional<Pose> getFirstPose(int cameraNum) {
        if (cameraNum < 0 || cameraNum >= processors.size()) {
            return Optional.empty();
        }
        return Detection.firstPose(getDetections(cameraNum));
    }

    public List<Detection> getDetections(int cameraNum) {
        return processors.get(cameraNum).getDetections().stream().map(Detection::new).collect(Collectors.toList());
    }

    public List<VisionPortal> getPortals() {
        return Collections.unmodifiableList(portals);
    }

    public List<AprilTagProcessor> getProcessors() {
        return Collections.unmodifiableList(processors);
    }

    @Override
    public void close() {
        if (closed) {
            return;
        }
        closed = true;
        RuntimeException failure = null;
        for (Runnable closer : portalClosers) {
            try {
                closer.run();
            } catch (RuntimeException e) {
                if (failure == null) {
                    failure = e;
                } else {
                    failure.addSuppressed(e);
                }
            }
        }
        if (failure != null) {
            throw failure;
        }
    }
}
