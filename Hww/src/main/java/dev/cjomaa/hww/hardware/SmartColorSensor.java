package dev.cjomaa.hww.hardware;

import android.graphics.Color;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import dev.cjomaa.hww.hardware.filters.DataFilter;
import dev.cjomaa.hww.hardware.filters.RollingAverage;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * A color sensor whose colors, HSV and distance are cached once per loop.
 * <p>
 * The gain stays at the driver's default until {@link #setGain(float)} is called.
 */
public class SmartColorSensor extends Device implements NormalizedColorSensor, WrappedDevice<NormalizedColorSensor> {
    private final NormalizedColorSensor colorSensor;
    private final HardwareCache<NormalizedRGBA> colorCache;
    private final HardwareCache<Hsv> hsvCache;
    private final HardwareCache<Double> distanceCacheMm;
    private DataFilter hueFilter = DataFilter.NONE;
    private DataFilter saturationFilter = DataFilter.NONE;
    private DataFilter valueFilter = DataFilter.NONE;

    SmartColorSensor(NormalizedColorSensor colorSensor, String name) {
        super(name);
        this.colorSensor = colorSensor;
        this.colorCache = cache(colorSensor::getNormalizedColors);
        this.hsvCache = cache(this::computeHsv);
        this.distanceCacheMm = colorSensor instanceof DistanceSensor
                ? cache(() -> ((DistanceSensor) colorSensor).getDistance(DistanceUnit.MM))
                : null;
    }

    @Override
    public NormalizedColorSensor getRaw() {
        return colorSensor;
    }

    /** @return the current color as HSV, after any HSV filters. */
    public Hsv getHsv() {
        return hsvCache.read();
    }

    /**
     * Smooths HSV readings. Each filter receives one sample per cache refresh. Pass {@code null}
     * for no filtering on a channel.
     */
    public void setHsvFilters(DataFilter hueFilter, DataFilter saturationFilter, DataFilter valueFilter) {
        this.hueFilter = hueFilter == null ? DataFilter.NONE : hueFilter;
        this.saturationFilter = saturationFilter == null ? DataFilter.NONE : saturationFilter;
        this.valueFilter = valueFilter == null ? DataFilter.NONE : valueFilter;
        boolean filtered = this.hueFilter != DataFilter.NONE
                || this.saturationFilter != DataFilter.NONE
                || this.valueFilter != DataFilter.NONE;
        hsvCache.setStrategy(filtered
                ? Caching.Strategy.UPDATE_WHEN_INVALIDATED
                : Caching.Strategy.VALID_UNTIL_INVALIDATED);
    }

    /** Applies a rolling average of {@code window} samples to each HSV channel; 0 or less turns filtering off. */
    public void setHsvRollingAverageWindow(int window) {
        if (window <= 0) {
            setHsvFilters(DataFilter.NONE, DataFilter.NONE, DataFilter.NONE);
            return;
        }
        setHsvFilters(
                new RollingAverage(window),
                new RollingAverage(window),
                new RollingAverage(window)
        );
    }

    /**
     * @param distanceUnit unit for the returned distance
     * @return the cached distance to the nearest obstruction in front of the sensor
     * @throws IllegalStateException if {@link #hasDistanceSensing()} returns false
     */
    public double getDistance(DistanceUnit distanceUnit) {
        if (distanceCacheMm != null) {
            return distanceUnit.fromUnit(DistanceUnit.MM, distanceCacheMm.read());
        } else {
            throw new IllegalStateException(
                    "Color sensor is not an instance of DistanceSensor, this color sensor likely doesn't support distance sensing.");
        }
    }

    /**
     * @return whether the underlying device supports {@link #getDistance(DistanceUnit)}
     */
    public boolean hasDistanceSensing() {
        return distanceCacheMm != null;
    }

    @Override
    public void setGain(float gain) {
        if (gain <= 0)
            throw new IllegalArgumentException("Gain must be positive");

        colorSensor.setGain(gain);
        // Cached readings were taken at the old gain.
        colorCache.invalidateCache();
        hsvCache.invalidateCache();
    }

    @Override
    public float getGain() {
        return colorSensor.getGain();
    }

    /**
     * @return the cached normalized color channels
     */
    @Override
    public NormalizedRGBA getNormalizedColors() {
        return colorCache.read();
    }

    /**
     * @return the device manufacturer reported by the SDK
     */
    @Override
    public Manufacturer getManufacturer() {
        return colorSensor.getManufacturer();
    }

    /**
     * @return the SDK product name. For the configuration name or port description, see {@link #getName()}.
     */
    @Override
    public String getDeviceName() {
        return colorSensor.getDeviceName();
    }

    /**
     * @return the SDK description of the device connection
     */
    @Override
    public String getConnectionInfo() {
        return colorSensor.getConnectionInfo();
    }

    /**
     * @return the device version reported by the SDK
     */
    @Override
    public int getVersion() {
        return colorSensor.getVersion();
    }

    /**
     * Restores the underlying device's SDK settings for a new opmode.
     */
    @Override
    public void resetDeviceConfigurationForOpMode() {
        colorSensor.resetDeviceConfigurationForOpMode();
    }

    /**
     * Closes the underlying SDK device.
     */
    @Override
    public void close() {
        colorSensor.close();
    }

    private Hsv computeHsv() {
        float[] hsv = new float[3];
        Color.colorToHSV(colorCache.read().toColor(), hsv);
        return new Hsv(
                normalizeHue((float) hueFilter.compute(hsv[0])),
                clamp01((float) saturationFilter.compute(hsv[1])),
                clamp01((float) valueFilter.compute(hsv[2]))
        );
    }

    private static float normalizeHue(float hue) {
        float normalized = hue % 360f;
        if (normalized < 0f) {
            normalized += 360f;
        }
        return normalized;
    }

    private static float clamp01(float value) {
        return Math.max(0f, Math.min(1f, value));
    }
}
