package dev.cjomaa.hww.hardware;

import android.util.Size;
import androidx.annotation.NonNull;
import dev.cjomaa.hww.hardware.filters.DataFilter;
import dev.cjomaa.hww.hardware.filters.RollingAverage;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.firstinspires.ftc.vision.opencv.PredominantColorProcessor;

import java.util.Arrays;

/**
 * Uses a camera as a color sensor: reports the predominant color inside a region of the image.
 * Readings only change when the camera delivers a new frame, so HSV filters get one sample per frame.
 */
public class SmartCameraColorSensor extends Device implements AutoCloseable {
    private static final ImageRegion DEFAULT_ROI = ImageRegion.asUnityCenterCoordinates(-0.6, 0.6, 0.6, -0.6);

    private final SmartCamera camera;
    private final PredominantColorProcessor processor;
    private final VisionPortal visionPortal;
    private DataFilter hueFilter = DataFilter.NONE;
    private DataFilter saturationFilter = DataFilter.NONE;
    private DataFilter valueFilter = DataFilter.NONE;
    private PredominantColorProcessor.Result lastAnalysis;
    private CameraColorReading lastReading;
    private Runnable releaseOwnership = () -> {};
    private boolean closed;

    SmartCameraColorSensor(SmartCamera camera) {
        this(camera, DEFAULT_ROI);
    }

    SmartCameraColorSensor(SmartCamera camera, ImageRegion roi) {
        super(requireCameraName(camera));
        if (roi == null) {
            throw new IllegalArgumentException("roi cannot be null");
        }

        this.camera = camera;
        this.processor = new PredominantColorProcessor.Builder()
                .setRoi(roi)
                // The SDK requires swatches. They only pick the processor's closestSwatch label,
                // which this class doesn't use; the measured color is the same either way.
                .setSwatches(PredominantColorProcessor.Swatch.values())
                .build();

        Size resolution = camera.getResolution();
        this.visionPortal = new VisionPortal.Builder()
                .addProcessor(processor)
                .setCameraResolution(resolution)
                .setCamera(camera.getRaw())
                .build();
    }

    /**
     * @return the latest predominant color as RGB, OpenCV HSV, YCrCb and filtered HSV.
     */
    public CameraColorReading getReading() {
        PredominantColorProcessor.Result analysis = processor.getAnalysis();
        if (analysis == null || analysis.HSV == null || analysis.RGB == null || analysis.YCrCb == null
                || analysis.HSV.length < 3 || analysis.RGB.length < 3 || analysis.YCrCb.length < 3) {
            return lastReading != null ? lastReading
                    : new CameraColorReading(new int[3], new int[3], new int[3], new Hsv(0f, 0f, 0f));
        }
        if (analysis == lastAnalysis && lastReading != null) {
            return lastReading;
        }

        int[] hsvOpenCv = analysis.HSV.clone();
        Hsv hsv = new Hsv(
                SmartColorSensor.normalizeHue((float) hueFilter.compute(hsvOpenCv[0] * 2f)),
                clamp01((float) saturationFilter.compute(hsvOpenCv[1] / 255f)),
                clamp01((float) valueFilter.compute(hsvOpenCv[2] / 255f)));

        lastAnalysis = analysis;
        lastReading = new CameraColorReading(analysis.RGB.clone(), hsvOpenCv, analysis.YCrCb.clone(), hsv);
        return lastReading;
    }

    /** @return the predominant color as HSV, after any HSV filters. */
    public Hsv getHsv() {
        return getReading().getHsv();
    }

    public PredominantColorProcessor getProcessor() {
        return processor;
    }

    public VisionPortal getVisionPortal() {
        return visionPortal;
    }

    public SmartCamera getCamera() {
        return camera;
    }

    /**
     * Smooths HSV readings. Each filter receives one sample per camera frame. Pass {@code null}
     * for no filtering on a channel.
     */
    public void setHsvFilters(DataFilter hueFilter, DataFilter saturationFilter, DataFilter valueFilter) {
        this.hueFilter = hueFilter == null ? DataFilter.NONE : hueFilter;
        this.saturationFilter = saturationFilter == null ? DataFilter.NONE : saturationFilter;
        this.valueFilter = valueFilter == null ? DataFilter.NONE : valueFilter;
        // The last reading went through the old filters.
        lastAnalysis = null;
        lastReading = null;
    }

    /** Applies a rolling average of {@code window} samples to each HSV channel; 0 or less turns filtering off. */
    public void setHsvRollingAverageWindow(int window) {
        if (window <= 0) {
            setHsvFilters(DataFilter.NONE, DataFilter.NONE, DataFilter.NONE);
            return;
        }
        setHsvFilters(
                new SmartColorSensor.CircularHueAverage(window),
                new RollingAverage(window),
                new RollingAverage(window)
        );
    }

    void onCloseRelease(Runnable releaseOwnership) {
        this.releaseOwnership = releaseOwnership;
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
            releaseOwnership.run();
        }
    }

    private static float clamp01(float value) {
        if (!Float.isFinite(value)) {
            return 0f;
        }
        return Math.max(0f, Math.min(1f, value));
    }

    private static String requireCameraName(SmartCamera camera) {
        if (camera == null) {
            throw new IllegalArgumentException("camera cannot be null");
        }
        return camera.getName() + "_cameraColorSensor";
    }

    /** The predominant color in the region, in several color spaces. */
    public static final class CameraColorReading {
        private final int[] rgb;
        private final int[] hsvOpenCv;
        private final int[] yCrCb;
        private final Hsv hsv;

        CameraColorReading(int[] rgb, int[] hsvOpenCv, int[] yCrCb, Hsv hsv) {
            this.rgb = rgb;
            this.hsvOpenCv = hsvOpenCv;
            this.yCrCb = yCrCb;
            this.hsv = hsv;
        }

        /** @return red, green, blue, each 0-255. */
        public int[] getRgb() {
            return rgb.clone();
        }

        /** @return OpenCV-style HSV: hue 0-180, saturation and value 0-255. Not filtered. */
        public int[] getHsvOpenCv() {
            return hsvOpenCv.clone();
        }

        /** @return luminance and the two chroma channels, each 0-255. */
        public int[] getYCrCb() {
            return yCrCb.clone();
        }

        /** @return HSV in the same units as {@link SmartColorSensor#getHsv()}, after any HSV filters. */
        public Hsv getHsv() {
            return hsv;
        }

        @NonNull
        @Override
        public String toString() {
            return "RGB=" + Arrays.toString(rgb) + ", " + hsv;
        }
    }
}
