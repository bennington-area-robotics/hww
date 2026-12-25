package dev.cjomaa.hww.hardware;

import com.qualcomm.robotcore.hardware.AnalogInput;
import dev.cjomaa.hww.hardware.filters.DataFilter;

/**
 * An analog input whose voltage is cached once per loop, optionally smoothed by a filter.
 * Sensor-specific classes such as {@link dev.cjomaa.hww.hardware.rev.RevPotentiometer}
 * wrap this rather than reading the hub themselves.
 */
public class SmartAnalogInput extends Device implements WrappedDevice<AnalogInput> {

    private final AnalogInput base;
    private final HardwareCache<Double> rawVoltageCache;
    private final HardwareCache<Double> voltageCache;
    private DataFilter filter = DataFilter.NONE;

    SmartAnalogInput(AnalogInput base, String name) {
        super(name);
        this.base = base;
        this.rawVoltageCache = cache(base::getVoltage);
        this.voltageCache = cache(() -> filter.compute(rawVoltageCache.read()));
    }

    @Override
    public AnalogInput getRaw() {
        return base;
    }

    /**
     * Smooths {@link #getVoltage()}. The filter receives one sample per loop; pass {@code null} or
     * {@link DataFilter#NONE} to turn filtering off.
     */
    public void setFilter(DataFilter filter) {
        this.filter = filter == null ? DataFilter.NONE : filter;
        voltageCache.setStrategy(this.filter != DataFilter.NONE
                ? Caching.Strategy.UPDATE_WHEN_INVALIDATED
                : Caching.Strategy.VALID_UNTIL_INVALIDATED);
    }

    /** @return the voltage after the filter set with {@link #setFilter(DataFilter)}, if any. */
    public double getVoltage() {
        return voltageCache.read();
    }

    /** @return the voltage before filtering. */
    public double getRawVoltage() {
        return rawVoltageCache.read();
    }

    public double getMaxVoltage() {
        return base.getMaxVoltage();
    }
}
