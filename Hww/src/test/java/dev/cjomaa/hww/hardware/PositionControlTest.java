package dev.cjomaa.hww.hardware;

import dev.cjomaa.hww.hardware.controllers.PID;
import org.junit.Test;

import java.util.Collections;

import static org.junit.Assert.*;

public class PositionControlTest {

    @Test
    public void clampedTravelLimitsTargetAndManualPower() {
        double[] measured = { 0.0 };
        double[] lastPower = { 0.0 };

        PositionControl lift = new PositionControl.Builder(
                Collections.emptyList(),
                p -> lastPower[0] = p,
                () -> measured[0],
                ControlResolution.UNKNOWN,
                () -> {})
                .controller(PID.builder().kP(0.1).build())
                .travel(Travel.clamped(0, 30))
                .tolerance(0.5)
                .build();

        assertTrue(Double.isNaN(lift.getError()));
        assertFalse(lift.isBusy());

        lift.setTarget(45);
        assertEquals(30.0, lift.getTarget(), 1e-6);
        assertTrue(lift.isBusy());
        lift.update();
        assertTrue(lastPower[0] > 0);

        measured[0] = 30.0;
        assertFalse(lift.isBusy());

        // At upper limit, manual power cannot push further past 30, but can pull back down.
        lift.setManualPower(0.6);
        lift.update();
        assertEquals(0.0, lastPower[0], 1e-6);

        lift.setManualPower(-0.4);
        lift.update();
        assertEquals(-0.4, lastPower[0], 1e-6);

        // Releasing manual control holds the current measured position.
        measured[0] = 18.0;
        lift.holdCurrentPosition();
        assertFalse(lift.isManual());
        assertEquals(18.0, lift.getTarget(), 1e-6);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsToleranceFinerThanHalfEncoderStep() {
        new PositionControl.Builder(
                Collections.emptyList(),
                p -> {},
                () -> 0.0,
                ControlResolution.MOTOR_POSITION_STEP,
                () -> {})
                .unitsPerTick(2.0) // resolution = 2.0, half-step = 1.0
                .controller(PID.builder().kP(0.1).build())
                .tolerance(0.5) // finer than 1.0 -> must throw
                .build();
    }

    @Test
    public void disableCutsPowerAndEnableResumesTarget() {
        double[] measured = { 0.0 };
        double[] lastPower = { 0.0 };

        PositionControl arm = new PositionControl.Builder(
                Collections.emptyList(),
                p -> lastPower[0] = p,
                () -> measured[0],
                ControlResolution.UNKNOWN,
                () -> {})
                .controller(PID.builder().kP(0.05).build())
                .tolerance(1.0)
                .build();

        arm.setTarget(20);
        arm.update();
        assertEquals(1.0, lastPower[0], 1e-6);

        arm.disable();
        assertEquals(0.0, lastPower[0], 1e-6);
        arm.update();
        assertEquals(0.0, lastPower[0], 1e-6);

        arm.enable();
        arm.update();
        assertEquals(1.0, lastPower[0], 1e-6);
    }
}
