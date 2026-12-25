package dev.cjomaa.hww.hardware;

import org.junit.Test;

import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.Assert.*;

public class VelocityUnwrapperTest {

    @Test
    public void passesNormalVelocityThroughUnchanged() {
        long[] nanos = { 0L };
        VelocityUnwrapper unwrapper = new VelocityUnwrapper(() -> nanos[0]);

        unwrapper.observe(0);
        nanos[0] = 50_000_000L; // 50 ms
        unwrapper.observe(500); // 10,000 ticks/s

        assertEquals(10_000.0, unwrapper.correct(10_000.0), 1e-6);
    }

    @Test
    public void unwrapsSigned16BitOverflowAbove32767() {
        long[] nanos = { 0L };
        VelocityUnwrapper unwrapper = new VelocityUnwrapper(() -> nanos[0]);

        // True speed = 50,000 ticks/s -> hub reports signed 16-bit wrapped value (50000 - 65536 = -15536).
        double trueSpeed = 50_000.0;
        short hubReported = (short) 50_000;

        int pos = 0;
        for (int i = 0; i < 4; i++) {
            unwrapper.observe(pos);
            nanos[0] += 50_000_000L;
            pos += (int) (trueSpeed * 0.05);
        }

        assertEquals(trueSpeed, unwrapper.correct(hubReported), 1e-6);
    }

    @Test
    public void lazyHardwareCacheSkipsSupplierUntilRead() {
        AtomicInteger reads = new AtomicInteger();
        HardwareCache<Integer> cache = new HardwareCache<>(reads::incrementAndGet);

        cache.invalidateCache();
        cache.invalidateCache();
        assertEquals(0, reads.get()); // unused sensor performs zero reads

        assertEquals(Integer.valueOf(1), cache.read());
        assertEquals(Integer.valueOf(1), cache.read());
        assertEquals(1, reads.get()); // second read in same loop hits cache

        cache.invalidateCache();
        assertEquals(Integer.valueOf(2), cache.read());
        assertEquals(2, reads.get());
    }
}
