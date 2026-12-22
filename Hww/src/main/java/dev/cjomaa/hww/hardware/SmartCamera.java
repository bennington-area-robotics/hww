package dev.cjomaa.hww.hardware;

import android.content.Context;
import android.graphics.ImageFormat;
import android.util.Size;
import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraCharacteristics;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.internal.camera.delegating.SwitchableCameraName;
import org.firstinspires.ftc.robotcore.internal.system.Deadline;
import dev.cjomaa.hww.utilities.Pose;
import org.firstinspires.ftc.vision.opencv.ImageRegion;

import java.util.Objects;
import java.util.function.BiConsumer;

/**
 * Wraps an SDK camera and its mounting pose relative to the robot. {@code hardware.camera(name, pose)}
 * creates the wrapper for {@link dev.cjomaa.hww.vision.AprilTagReader} or {@link #asColorSensor()}.
 * <p>
 * A level camera has zero pitch in HWW. The wrapper subtracts 90° from the supplied pitch for the SDK
 * AprilTag processor, whose zero pitch points upward. {@link #getPose()} returns the adjusted pose.
 */
public class SmartCamera extends Device implements CameraName, WrappedDevice<CameraName> {
    private final CameraName cameraName;
    private final Pose pose;
    private final BiConsumer<String, Runnable> onClose;
    private String activePortalOwner;
    private Object activePortalToken;
    private SmartCameraColorSensor colorSensor;
    private ImageRegion colorSensorRegion;

    /**
     * @param cameraName base camera object to operate on.
     * @param name configured name of the camera to create.
     * @param pose pose of the camera relative to the robot. The pitch is adjusted -90 degrees for the processor.
     * @param onClose registers cleanup to run when the opmode ends.
     */
    SmartCamera(CameraName cameraName, String name, Pose pose, BiConsumer<String, Runnable> onClose) {
        super(name);
        this.cameraName = cameraName;
        this.pose = pose.plusPitch(-90);
        this.onClose = onClose;
    }

    @Override
    public CameraName getRaw() {
        return cameraName;
    }

    public Position getPosition() {
        return pose.getPosition();
    }

    public YawPitchRollAngles getAngles() {
        return pose.getAngles();
    }

    public Pose getPose() {
        return pose;
    }

    /**
     * @return this camera's color sensor, reading the predominant color in the middle of the image.
     * The first call starts a VisionPortal; later calls return the same sensor.
     */
    public SmartCameraColorSensor asColorSensor() {
        return colorSensor != null ? colorSensor : asColorSensor(null);
    }

    /**
     * @return this camera's color sensor, reading the predominant color inside {@code roi}. The first
     * call starts a VisionPortal; later calls must pass the same region object and get the same sensor.
     * @throws IllegalStateException if the sensor was already created with a different region.
     */
    public SmartCameraColorSensor asColorSensor(ImageRegion roi) {
        if (colorSensor == null) {
            checkPortalAvailable("color sensor");
            SmartCameraColorSensor created = roi == null
                    ? new SmartCameraColorSensor(this)
                    : new SmartCameraColorSensor(this, roi);
            colorSensor = created;
            colorSensorRegion = roi;
            Runnable release = registerPortal("color sensor", created::close);
            created.onCloseRelease(() -> {
                if (colorSensor == created) {
                    colorSensor = null;
                    colorSensorRegion = null;
                }
                release.run();
            });
        } else if (roi != colorSensorRegion) {
            throw new IllegalStateException(getName() + " already has a color sensor with a different region."
                    + " A camera can only run one; create it once and share it.");
        }
        return colorSensor;
    }

    /**
     * Reserves this camera for a {@code VisionPortal} owner and registers its close action with
     * {@link Hardware}. Throws if another portal already owns this camera.
     *
     * @return a token-scoped release callback for this specific reservation
     */
    public Runnable registerPortal(String owner, Runnable closeAction) {
        Objects.requireNonNull(owner, "owner");
        Objects.requireNonNull(closeAction, "closeAction");
        checkPortalAvailable(owner);
        Object token = new Object();
        activePortalOwner = owner;
        activePortalToken = token;
        Runnable release = () -> releasePortalToken(token);
        onClose.accept(getName() + " " + owner, () -> {
            try {
                closeAction.run();
            } finally {
                release.run();
            }
        });
        return release;
    }

    private void releasePortalToken(Object token) {
        if (activePortalToken == token) {
            activePortalToken = null;
            activePortalOwner = null;
        }
    }

    private void checkPortalAvailable(String requestedOwner) {
        if (activePortalOwner != null) {
            throw new IllegalStateException(getName() + " is already in use by " + activePortalOwner
                    + ", so it can't also run " + requestedOwner + ".");
        }
    }

    public Size getResolution() {
        org.firstinspires.ftc.robotcore.external.android.util.Size ftcSize = getRaw().getCameraCharacteristics()
                .getDefaultSize(ImageFormat.YUY2);
        if (ftcSize == null) {
            throw new IllegalStateException(getName()
                    + ": couldn't read default YUY2 resolution; check that the webcam is connected.");
        }
        return new Size(ftcSize.getWidth(), ftcSize.getHeight());
    }

    /**
     * @return whether {@link #getRaw()} identifies a webcam
     * @see WebcamName
     */
    @Override
    public boolean isWebcam() {
        return getRaw().isWebcam();
    }

    /**
     * @return whether {@link #getRaw()} identifies a built-in phone camera
     * @see BuiltinCameraName
     */
    @Override
    public boolean isCameraDirection() {
        return getRaw().isCameraDirection();
    }

    /**
     * @return whether {@link #getRaw()} represents a group of cameras that support switching
     * @see SwitchableCameraName
     */
    @Override
    public boolean isSwitchable() {
        return getRaw().isSwitchable();
    }

    /**
     * @return whether the SDK classifies the underlying camera as unknown
     */
    @Override
    public boolean isUnknown() {
        return getRaw().isUnknown();
    }

    /**
     * Requests camera permission if needed. The SDK delivers the result through {@code continuation}, which
     * may run before this method returns. Canceling the deadline aborts a pending request and reports
     * {@code false}.
     * @param context Android context for the permission request
     * @param deadline time limit for obtaining permission
     * @param continuation dispatcher and callback for the permission result
     * @throws IllegalArgumentException if the SDK cannot identify the camera
     * @see #requestCameraPermission
     * @noinspection JavadocDeclaration
     */
    @Override
    public void asyncRequestCameraPermission(Context context, Deadline deadline,
                                             Continuation<? extends Consumer<Boolean>> continuation) {
        getRaw().asyncRequestCameraPermission(context, deadline, continuation);
    }

    /**
     * Blocks until the SDK resolves the camera permission request or the deadline expires.
     * @param deadline time limit for obtaining permission
     * @return whether the SDK granted camera access
     * @see #asyncRequestCameraPermission
     */
    @Override
    public boolean requestCameraPermission(Deadline deadline) {
        return getRaw().requestCameraPermission(deadline);
    }

    /**
     * @return the camera's supported capabilities, or an empty set of properties on error
     */
    @Override
    public CameraCharacteristics getCameraCharacteristics() {
        return getRaw().getCameraCharacteristics();
    }
}
