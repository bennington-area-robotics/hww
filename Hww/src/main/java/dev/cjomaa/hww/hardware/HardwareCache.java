package dev.cjomaa.hww.hardware;

import org.firstinspires.ftc.robotcore.external.Supplier;

import java.util.Objects;

/**
 * Stores one reading from a supplier. By default, invalidation immediately refreshes the value. See
 * {@link Caching.Strategy} for other refresh policies.
 * @param <T> type of reading
 */
public class HardwareCache<T> implements Caching {
    private T cachedValue;
    private boolean cacheValid = false;
    private Strategy strategy = Strategy.UPDATE_WHEN_INVALIDATED;
    private final Supplier<T> valueSupplier;

    /**
     * @param valueSupplier reads the device when the cache refreshes
     */
    public HardwareCache(Supplier<T> valueSupplier) {
        this.valueSupplier = valueSupplier;
    }

    /**
     * Refreshes immediately under {@link Strategy#UPDATE_WHEN_INVALIDATED}. Other strategies defer the
     * refresh until the next read.
     */
    @Override
    public void invalidateCache() {
        if (strategy == Strategy.UPDATE_WHEN_INVALIDATED) {
            updateCache();
        } else {
            this.cacheValid = false;
        }
    }

    /**
     * Updates the cache by fetching the latest value from the supplier.
     */
    @Override
    public void updateCache() {
        this.cachedValue = valueSupplier.get();
        cacheValid = true;
    }

    /**
     * Refreshes an invalid cache before returning its value. {@link Strategy#ALWAYS_UPDATE} forces a refresh
     * on every read. {@link Strategy#INVALID_AFTER_FIRST_READ} marks the value invalid after each read.
     */
    public T read() {
        if (!cacheValid || strategy == Strategy.ALWAYS_UPDATE) {
            updateCache();
        }

        if (strategy == Strategy.INVALID_AFTER_FIRST_READ) {
            invalidateCache();
        }

        return cachedValue;
    }

    /**
     * @return whether the cache holds a valid reading
     */
    public boolean isCacheValid() {
        return cacheValid;
    }

    /**
     * Changes the refresh strategy and marks the cached value invalid without calling the supplier.
     */
    public void setStrategy(Strategy strategy) {
        this.strategy = Objects.requireNonNull(strategy, "strategy");
        cacheValid = false;
    }

    /**
     * @return the current refresh strategy
     */
    public Strategy getStrategy() {
        return strategy;
    }

    /**
     * Reads the supplier once, caches the result, and returns it.
     */
    public T updateAndGet() {
        updateCache();
        return cachedValue;
    }
}
