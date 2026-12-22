package dev.cjomaa.hww.hardware;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import dev.cjomaa.hww.hardware.limelight.LimelightResult;
import dev.cjomaa.hww.utilities.Pose;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraCharacteristics;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.junit.jupiter.api.Test;

import java.util.Collections;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

class VisionAndColorTest {
    private interface ColorAndDistance extends NormalizedColorSensor, DistanceSensor {
    }

    @Test
    void circularHueAveragePreservesRedAcrossZeroBoundary() {
        SmartColorSensor.CircularHueAverage filter = new SmartColorSensor.CircularHueAverage(2);
        filter.compute(358.0);
        double avg = filter.compute(2.0);
        assertTrue(avg < 1.0 || avg > 359.0, "Expected red near 0°, got " + avg);
    }

    @Test
    void smartColorSensorDefaultsToLazyCachingAndDoesNotPollUnusedDistance() {
        ColorAndDistance raw = mock(ColorAndDistance.class);
        NormalizedRGBA red = new NormalizedRGBA();
        red.red = 1.0f;
        red.green = 0.0f;
        red.blue = 0.0f;
        red.alpha = 1.0f;
        when(raw.getNormalizedColors()).thenReturn(red);
        when(raw.getDistance(DistanceUnit.MM)).thenReturn(50.0);

        SmartColorSensor sensor = new SmartColorSensor(raw, "color");
        for (Caching cache : sensor.getCaches()) {
            cache.invalidateCache();
        }
        verify(raw, never()).getNormalizedColors();
        verify(raw, never()).getDistance(any());

        Hsv hsv = sensor.getHsv();
        assertEquals(0.0f, hsv.getHue(), 1e-3f);
        assertEquals(1.0f, hsv.getSaturation(), 1e-3f);
        assertEquals(1.0f, hsv.getValue(), 1e-3f);
        verify(raw, times(1)).getNormalizedColors();
        verify(raw, never()).getDistance(any());
    }

    @Test
    void smartCameraThrowsClearErrorWhenResolutionMissingAndGuardsPortalOwnership() {
        CameraName camName = mock(CameraName.class);
        CameraCharacteristics chars = mock(CameraCharacteristics.class);
        when(camName.getCameraCharacteristics()).thenReturn(chars);
        when(chars.getDefaultSize(anyInt())).thenReturn(null);

        SmartCamera camera = new SmartCamera(camName, "Webcam 1", new Pose(0, 0, 0), (label, close) -> {});
        IllegalStateException ex = assertThrows(IllegalStateException.class, camera::getResolution);
        assertTrue(ex.getMessage().contains("Webcam 1"));

        Runnable releaseFirst = camera.registerPortal("AprilTagReader", () -> {});
        assertThrows(IllegalStateException.class, () -> camera.registerPortal("color sensor", () -> {}));
        releaseFirst.run();
        Runnable releaseSecond = camera.registerPortal("color sensor", () -> {});
        // Re-running an old release handle must NOT release the replacement owner
        releaseFirst.run();
        assertThrows(IllegalStateException.class, () -> camera.registerPortal("AprilTagReader", () -> {}));
        releaseSecond.run();
        assertDoesNotThrow(() -> camera.registerPortal("AprilTagReader", () -> {}));
    }

    @Test
    void limelightRejectsNonFiniteMaxResultAgeAtSetter() {
        com.qualcomm.hardware.limelightvision.Limelight3A raw =
                mock(com.qualcomm.hardware.limelightvision.Limelight3A.class);
        SmartLimelight3A limelight = new SmartLimelight3A("limelight", raw);
        try {
            assertThrows(IllegalArgumentException.class,
                    () -> limelight.setMaxResultAgeMs(Double.POSITIVE_INFINITY));
            assertThrows(IllegalArgumentException.class,
                    () -> limelight.setMaxResultAgeMs(Double.NaN));
        } finally {
            limelight.stopBackgroundWork();
        }
    }

    @Test
    void limelightPlaceholderResultWithZeroTimestampIsNotFresh() {
        LLResult empty = mock(LLResult.class);
        when(empty.getTimestamp()).thenReturn(0.0);
        when(empty.isValid()).thenReturn(false);

        LimelightResult result = new LimelightResult(empty);
        assertFalse(result.isFresh());
        assertFalse(result.isValid());
        assertEquals(Double.POSITIVE_INFINITY, result.getAgeMs());
    }

    @Test
    void limelightGetDetectionsHandlesNullClassName() {
        LLResult raw = mock(LLResult.class);
        LLResultTypes.DetectorResult det = mock(LLResultTypes.DetectorResult.class);
        when(det.getClassName()).thenReturn(null);
        when(raw.getTimestamp()).thenReturn(12345.0);
        when(raw.getDetectorResults()).thenReturn(Collections.singletonList(det));

        LimelightResult result = new LimelightResult(raw);
        assertTrue(result.getDetections("sample").isEmpty());
        assertEquals(1, result.getDetections(null).size());
    }
}
