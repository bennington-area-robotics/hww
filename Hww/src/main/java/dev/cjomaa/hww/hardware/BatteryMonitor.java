package dev.cjomaa.hww.hardware;

import java.util.function.DoubleSupplier;
import java.util.function.LongSupplier;

/**
 * Samples the hub's input voltage on the first call to {@link #getVoltage()} and at most once per interval
 * afterward. Each sample requires a separate hub request. Valid readings after the first contribute half of
 * the new smoothed value.
 */
final class BatteryMonitor {
    /** Minimum accepted battery voltage in volts. */
    static final double MIN_VALID_VOLTS = 7;
    private static final double MAX_VALID_VOLTS = 20;
    /** How much of each new reading goes into the smoothed value. */
    private static final double SMOOTHING = 0.5;

    private final DoubleSupplier read;
    private final LongSupplier clock;
    private long intervalNanos = 100_000_000L;
    private boolean inUse;
    private boolean everRead;
    private long lastReadNanos;
    private double voltage = Double.NaN;

    BatteryMonitor(DoubleSupplier read, LongSupplier clock) {
        this.read = read;
        this.clock = clock;
    }

    void setIntervalMs(long intervalMs) {
        if (intervalMs <= 0 || intervalMs > Long.MAX_VALUE / 1_000_000L) {
            throw new IllegalArgumentException("interval must be positive");
        }
        intervalNanos = intervalMs * 1_000_000L;
    }

    /** Samples at loop start if periodic sampling is active and the interval has elapsed. */
    void update() {
        if (inUse && clock.getAsLong() - lastReadNanos >= intervalNanos) {
            readNow();
        }
    }

    /** @return the smoothed voltage, or NaN if no valid reading has come in yet. Starts the periodic reads. */
    double getVoltage() {
        inUse = true;
        if (!everRead) {
            readNow();
        }
        return voltage;
    }

    private void readNow() {
        everRead = true;
        lastReadNanos = clock.getAsLong();
        double reading;
        try {
            reading = read.getAsDouble();
        } catch (RuntimeException e) {
            return;
        }
        if (!(reading >= MIN_VALID_VOLTS && reading <= MAX_VALID_VOLTS)) {
            return;
        }
        voltage = Double.isNaN(voltage) ? reading : voltage + SMOOTHING * (reading - voltage);
    }

    /**
     * Multiplies {@code power} by {@code referenceVolts / batteryVolts} when compensation is enabled and a
     * valid reading is available. Always clamps the result to [-1, 1].
     */
    static double compensate(double power, double referenceVolts, double batteryVolts) {
        if (!Double.isFinite(power)) {
            return 0;
        }
        if (referenceVolts > 0 && Double.isFinite(batteryVolts) && batteryVolts >= MIN_VALID_VOLTS) {
            power *= referenceVolts / batteryVolts;
        }
        return Math.max(-1, Math.min(1, power));
    }
}
