package dev.cjomaa.hww.hardware.controllers;

import org.junit.jupiter.api.Test;

import java.util.concurrent.atomic.AtomicLong;

import static org.junit.jupiter.api.Assertions.*;

class PIDControllerTest {
    @Test
    void derivativeOnMeasurementAvoidsDerivativeKickOnTargetStep() {
        AtomicLong nanos = new AtomicLong(0);
        PID pid = new PID(() -> 0.0, () -> 0.0, () -> 0.1, () -> 0.0,
                Feedforward.NONE, 1.0, null, 0.0, 0.0, 0.0) {
            @Override
            protected long nanoTime() {
                return nanos.get();
            }
        };

        pid.calculate(0, 0);
        nanos.addAndGet(10_000_000L);
        // Sudden target step from 0 -> 100 while measurement stays at 0: no derivative kick!
        pid.calculate(100, 0);
        assertEquals(0.0, pid.dResult(), 1e-9);

        nanos.addAndGet(10_000_000L);
        // Measurement moves +10 units in 0.01 s -> rate = +1000 -> D = -0.1 * 1000 = -100
        pid.calculate(100, 10);
        assertEquals(-100.0, pid.dResult(), 1e-6);

        // Long pause (1.0 s) with 1 unit movement uses actual rawDt (1.0 s), not capped 0.1 s
        nanos.addAndGet(1_000_000_000L);
        pid.calculate(100, 11);
        assertEquals(-0.1, pid.dResult(), 1e-6);
    }

    @Test
    void dtCapPreventsIntegralSpikeAfterLongPause() {
        AtomicLong nanos = new AtomicLong(0);
        PID pid = new PID(() -> 0.0, () -> 1.0, () -> 0.0, () -> 0.0,
                Feedforward.NONE, 1.0, null, 0.0, 0.0, 0.0) {
            @Override
            protected long nanoTime() {
                return nanos.get();
            }
        };

        pid.calculate(1.0, 0.0);
        // 5 second pause should be capped to 0.1 s for integration
        nanos.addAndGet(5_000_000_000L);
        pid.calculate(1.0, 0.0);
        assertEquals(0.1, pid.iResult(), 1e-6);
    }

    @Test
    void antiWindupDoesNotIntegrateFurtherWhileSaturated() {
        AtomicLong nanos = new AtomicLong(0);
        PID pid = new PID(() -> 2.0, () -> 1.0, () -> 0.0, () -> 0.0,
                Feedforward.NONE, 1.0, null, 0.0, 0.0, 0.0) {
            @Override
            protected long nanoTime() {
                return nanos.get();
            }
        };

        // P = 2.0 * 1.0 = 2.0 > 1.0 (already saturated in + direction)
        pid.calculate(1.0, 0.0);
        nanos.addAndGet(50_000_000L);
        pid.calculate(1.0, 0.0);
        assertEquals(0.0, pid.iResult(), 1e-9);

        // Crossing limit from unsaturated state fills remaining headroom (1.0 - 0.2 = 0.8) instead of staying at 0
        PID headroomPid = new PID(() -> 0.2, () -> 10.0, () -> 0.0, () -> 0.0,
                Feedforward.NONE, 1.0, null, 0.0, 0.0, 0.0) {
            @Override
            protected long nanoTime() {
                return nanos.get();
            }
        };
        headroomPid.calculate(1.0, 0.0);
        nanos.addAndGet(100_000_000L);
        double output = headroomPid.calculate(1.0, 0.0);
        assertEquals(0.8, headroomPid.iResult(), 1e-6);
        assertEquals(1.0, output, 1e-6);
    }

    @Test
    void deadbandHoldsAccumulatedIntegralWithoutChatter() {
        AtomicLong nanos = new AtomicLong(0);
        PID pid = new PID(() -> 0.1, () -> 1.0, () -> 0.0, () -> 0.05,
                Feedforward.NONE, 1.0, null, 0.5, 0.0, 0.0) {
            @Override
            protected long nanoTime() {
                return nanos.get();
            }
        };

        pid.calculate(2.0, 0.0);
        nanos.addAndGet(100_000_000L);
        pid.calculate(2.0, 0.0);
        double accumulated = pid.iResult();
        assertTrue(accumulated > 0.1);

        // Enter deadband: P and kS drop to 0, integral holds steady without growing
        nanos.addAndGet(100_000_000L);
        double out = pid.calculate(2.0, 1.8);
        assertEquals(0.0, pid.pResult(), 1e-9);
        assertEquals(0.0, pid.sResult(), 1e-9);
        assertEquals(accumulated, pid.iResult(), 1e-9);
        assertEquals(accumulated, out, 1e-9);
    }

    @Test
    void nanMeasurementDoesNotPoisonPidState() {
        AtomicLong nanos = new AtomicLong(0);
        PID pid = new PID(() -> 0.1, () -> 0.5, () -> 0.01, () -> 0.0,
                Feedforward.NONE, 1.0, null, 0.0, 0.0, 0.0) {
            @Override
            protected long nanoTime() {
                return nanos.get();
            }
        };

        pid.calculate(10, 0);
        nanos.addAndGet(20_000_000L);
        assertEquals(0.0, pid.calculate(10, Double.NaN), 1e-9);

        nanos.addAndGet(20_000_000L);
        double recovered = pid.calculate(10, 2);
        assertTrue(Double.isFinite(recovered));
    }

    @Test
    void velocityPidCalculateFromPositionIgnoresSubSameLoopCalls() {
        AtomicLong nanos = new AtomicLong(0);
        VelocityPID pid = new VelocityPID(() -> 0.01, () -> 0.0, () -> 0.0,
                Feedforward.NONE, 1.0, null) {
            @Override
            protected long nanoTime() {
                return nanos.get();
            }
        };

        pid.calculateFromPosition(100, 0);
        nanos.addAndGet(20_000_000L);
        pid.calculateFromPosition(100, 2);
        assertEquals(100.0, pid.getCurrentVelocity(), 1e-6);

        // Second call 10 microseconds later (same loop) must NOT zero out estimated velocity
        nanos.addAndGet(10_000L);
        pid.calculateFromPosition(100, 2);
        assertEquals(100.0, pid.getCurrentVelocity(), 1e-6);
    }
}
