package dev.cjomaa.hww.hardware.filters;

import androidx.annotation.NonNull;

import java.util.ArrayDeque;

/** Averages the last {@code maxSize} values: {@link #compute(double)} adds one and returns the new average. */
public class RollingAverage implements DataFilter {
    private int maxSize;
    private final ArrayDeque<Double> values;

    public RollingAverage(int maxSize) {
        if (maxSize <= 0) {
            throw new IllegalArgumentException("maxSize must be greater than 0, not " + maxSize);
        }
        this.maxSize = maxSize;
        this.values = new ArrayDeque<>(maxSize);
    }

    public void add(double value) {
        if (!Double.isFinite(value)) {
            return;
        }
        if (values.size() >= maxSize) {
            values.pollFirst();
        }
        values.addLast(value);
    }

    public double getAverage() {
        if (values.isEmpty()) {
            return 0.0;
        }
        double total = 0.0;
        for (double value : values) {
            total += value;
        }
        return total / values.size();
    }

    public double compute(double newValue) {
        add(newValue);
        return getAverage();
    }

    public int size() {
        return values.size();
    }

    public void setMaxSize(int newMaxSize) {
        if (newMaxSize <= 0) {
            throw new IllegalArgumentException("maxSize must be greater than 0, not " + newMaxSize);
        }

        this.maxSize = newMaxSize;

        // Trim excess values if the new maxSize is smaller
        while (values.size() > maxSize) {
            values.pollFirst();
        }
    }

    public int getMaxSize() {
        return maxSize;
    }

    @Override
    public void reset() {
        values.clear();
    }

    @NonNull
    @Override
    public String toString() {
        return values.toString();
    }
}
