package dev.cjomaa.hww.hardware;

import dev.cjomaa.hww.hardware.controllers.PID;
import dev.cjomaa.hww.hardware.controllers.TrapezoidProfile;
import dev.cjomaa.hww.hardware.controllers.VelocityPID;
import dev.cjomaa.hww.hardware.filters.LowPassFilter;
import dev.cjomaa.hww.hardware.filters.RollingAverage;
import dev.cjomaa.hww.hardware.filters.SlewRateLimiter;
import org.junit.jupiter.api.Test;

import java.util.Collections;
import java.util.concurrent.atomic.AtomicLong;
import java.util.concurrent.atomic.AtomicReference;

import static org.junit.jupiter.api.Assertions.*;

class ControlsSafetyTest {
    @Test
    void outsideToleranceTreatsNanAndInfinityAsBusy() {
        assertTrue(ControlResolution.outsideTolerance(Double.NaN, 1.0, 10.0));
        assertTrue(ControlResolution.outsideTolerance(Double.POSITIVE_INFINITY, 1.0, 10.0));
        assertTrue(ControlResolution.outsideTolerance(Double.NaN, 0.0, 10.0));
        assertFalse(ControlResolution.outsideTolerance(0.5, 1.0, 10.0));
    }

    @Test
    void batteryCompensateZeroesNonFinitePowerAndIgnoresInfiniteVoltage() {
        assertEquals(0.0, BatteryMonitor.compensate(Double.NaN, 12.0, 12.0));
        assertEquals(0.0, BatteryMonitor.compensate(Double.POSITIVE_INFINITY, 12.0, 12.0));
        assertEquals(0.5, BatteryMonitor.compensate(0.5, 12.0, Double.POSITIVE_INFINITY), 1e-9);
    }

    @Test
    void positionControlRejectsContinuousPidAndNonFiniteOrNegativeInputs() {
        double[] pos = {0};
        double[] out = {0};
        PositionControl.Builder continuousPid = new PositionControl.Builder(
                Collections.emptyList(), v -> out[0] = v, () -> pos[0], ControlResolution.UNKNOWN, () -> {})
                .controller(PID.builder().kP(0.1).continuous().build())
                .tolerance(1);
        assertThrows(IllegalStateException.class, continuousPid::build);

        PositionControl.Builder negativeScale = new PositionControl.Builder(
                Collections.emptyList(), v -> out[0] = v, () -> pos[0], ControlResolution.UNKNOWN, () -> {});
        assertThrows(IllegalArgumentException.class, () -> negativeScale.unitsPerTick(-1));
        assertThrows(IllegalArgumentException.class, () -> negativeScale.unitsPerTick(Double.POSITIVE_INFINITY));
        assertThrows(IllegalArgumentException.class, () -> negativeScale.tolerance(Double.POSITIVE_INFINITY));
        assertThrows(IllegalArgumentException.class, () -> negativeScale.profile(Double.POSITIVE_INFINITY, 10));

        PositionControl control = new PositionControl.Builder(
                Collections.emptyList(), v -> out[0] = v, () -> pos[0], ControlResolution.UNKNOWN, () -> {})
                .controller(PID.builder().kP(0.1).build())
                .tolerance(1)
                .build();
        assertThrows(IllegalArgumentException.class, () -> control.setTarget(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> control.setTarget(Double.POSITIVE_INFINITY));
        assertThrows(IllegalArgumentException.class, () -> control.resetPosition(Double.NaN));
    }

    @Test
    void positionControlNanSensorStaysBusyAndOutputsZero() {
        double[] pos = {0};
        double[] out = {0.5};
        PositionControl control = new PositionControl.Builder(
                Collections.emptyList(), v -> out[0] = v, () -> pos[0], ControlResolution.UNKNOWN, () -> {})
                .controller(PID.builder().kP(0.1).build())
                .tolerance(1)
                .build();
        control.setTarget(10);
        pos[0] = Double.NaN;
        control.update();

        assertEquals(0.0, out[0]);
        assertTrue(control.isBusy());
    }

    @Test
    void profileClockStartsLazilyOnFirstUpdateAndReplansOnContinuousReanchor() {
        double[] pos = {0};
        double[] out = {0};
        AtomicLong nanos = new AtomicLong(0);
        PositionControl control = new PositionControl.Builder(
                Collections.emptyList(), v -> out[0] = v, () -> pos[0], ControlResolution.UNKNOWN, () -> {})
                .controller(PID.builder().kP(0.01).build())
                .travel(Travel.continuous(360))
                .profile(100, 100)
                .tolerance(1)
                .clock(nanos::get)
                .build();

        control.setTarget(90);
        // Simulate 5 seconds passing during onInitialize() before the first update()
        nanos.addAndGet(5_000_000_000L);
        assertEquals(0.0, control.getSetpoint().getPosition(), 1e-6);
        assertTrue(control.isBusy());

        // First update starts the profile clock at t=0
        control.update();
        assertEquals(0.0, control.getSetpoint().getPosition(), 1e-6);

        // Advance 0.5s, then jump measured position past half-turn to force reanchor
        nanos.addAndGet(500_000_000L);
        pos[0] = 350;
        control.update();
        // After reanchor, target shifts to 450 and profile replans cleanly from 350
        assertEquals(450.0, control.getTarget(), 1e-6);
        assertEquals(350.0, control.getSetpoint().getPosition(), 1e-6);
    }

    @Test
    void profilePreservedOrPlannedWhenSensorTemporarilyReturnsNan() {
        double[] pos = {Double.NaN};
        double[] out = {0};
        AtomicLong nanos = new AtomicLong(0);
        PositionControl control = new PositionControl.Builder(
                Collections.emptyList(), v -> out[0] = v, () -> pos[0], ControlResolution.UNKNOWN, () -> {})
                .controller(PID.builder().kP(0.01).build())
                .travel(Travel.clamped(0, 100))
                .profile(10, 10)
                .tolerance(1)
                .clock(nanos::get)
                .build();

        // Target set while sensor is NaN: defers profile rather than jumping unprofiled on recovery
        control.setTarget(50);
        control.update();
        assertEquals(0.0, out[0], 1e-9);

        // Sensor recovers at position 10 -> profile starts from 10 (not jumping straight to 50)
        pos[0] = 10;
        control.update();
        assertEquals(10.0, control.getSetpoint().getPosition(), 1e-6);
        assertTrue(control.isBusy());

        // Advance along profile, then sensor drops to NaN while retargeting -> keeps active profile setpoint
        nanos.addAndGet(500_000_000L);
        double midPos = control.getSetpoint().getPosition();
        assertTrue(midPos > 10.0 && midPos < 50.0);
        pos[0] = Double.NaN;
        control.setTarget(80);
        assertEquals(midPos, control.getSetpoint().getPosition(), 1e-6);
    }

    @Test
    void fusedPositionIgnoresNanReadingsWithoutPoisoningEstimate() {
        double[] rel = {10};
        double[] abs = {10};
        AtomicLong nanos = new AtomicLong(0);
        FusedPosition fused = new FusedPosition(() -> rel[0], e -> abs[0], 1.0, nanos::get);

        assertEquals(10.0, fused.get(), 1e-9);
        nanos.addAndGet(100_000_000L);
        rel[0] = 15;
        abs[0] = Double.NaN;
        assertEquals(15.0, fused.get(), 1e-9);
        assertTrue(Double.isNaN(fused.getDisagreement()));

        nanos.addAndGet(100_000_000L);
        rel[0] = Double.NaN;
        abs[0] = 15;
        assertEquals(15.0, fused.get(), 1e-9);

        nanos.addAndGet(100_000_000L);
        rel[0] = 20;
        abs[0] = 20;
        assertEquals(20.0, fused.get(), 1e-9);
    }

    @Test
    void velocityControlRejectsNonFiniteTargetAndNegativeScale() {
        double[] vel = {0};
        double[] out = {0};
        VelocityControl.Builder builder = new VelocityControl.Builder(
                Collections.emptyList(), v -> out[0] = v, () -> vel[0], ControlResolution.UNKNOWN, () -> {});
        assertThrows(IllegalArgumentException.class, () -> builder.unitsPerTick(-1));
        assertThrows(IllegalArgumentException.class, () -> builder.maxAcceleration(Double.POSITIVE_INFINITY));

        VelocityControl control = builder
                .controller(VelocityPID.builder().kP(0.01).build())
                .tolerance(5)
                .build();
        assertThrows(IllegalArgumentException.class, () -> control.setTarget(Double.NaN));
        control.setTarget(100);
        assertEquals(100.0, control.getCommandedVelocity(), 1e-9);
    }

    @Test
    void filtersRejectInvalidConfigAndIgnoreNanSamples() {
        assertThrows(IllegalArgumentException.class, () -> new RollingAverage(0));
        assertThrows(IllegalArgumentException.class, () -> new RollingAverage(-2));
        RollingAverage avg = new RollingAverage(2);
        assertEquals(10.0, avg.compute(10.0), 1e-9);
        assertEquals(10.0, avg.compute(Double.NaN), 1e-9);
        assertEquals(15.0, avg.compute(20.0), 1e-9);

        assertThrows(IllegalArgumentException.class, () -> new LowPassFilter(Double.POSITIVE_INFINITY));
        AtomicLong nanos = new AtomicLong(0);
        LowPassFilter lpf = new LowPassFilter(0.1) {
            @Override
            protected long nanoTime() {
                return nanos.get();
            }
        };
        assertEquals(10.0, lpf.compute(10.0), 1e-9);
        nanos.addAndGet(100_000_000L);
        assertEquals(10.0, lpf.compute(Double.NaN), 1e-9);

        SlewRateLimiter slew = new SlewRateLimiter(10.0) {
            @Override
            protected long nanoTime() {
                return nanos.get();
            }
        };
        assertThrows(IllegalArgumentException.class, () -> slew.reset(Double.NaN));
        slew.reset(5.0);
        assertEquals(5.0, slew.compute(Double.NaN), 1e-9);
    }

    @Test
    void trapezoidProfileValidatesFiniteEndpoints() {
        assertThrows(IllegalArgumentException.class, () -> new TrapezoidProfile(10, 10, Double.NaN, 0, 10));
        assertThrows(IllegalArgumentException.class, () -> new TrapezoidProfile(10, 10, 0, Double.POSITIVE_INFINITY, 10));
        assertThrows(IllegalArgumentException.class, () -> new TrapezoidProfile(10, 10, 0, 0, Double.NaN));
        AtomicReference<TrapezoidProfile> profile = new AtomicReference<>(new TrapezoidProfile(10, 10, 0, 0, 5));
        assertEquals(5.0, profile.get().sample(profile.get().getTotalTime()).getPosition(), 1e-6);
    }
}
