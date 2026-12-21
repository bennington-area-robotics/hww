package dev.cjomaa.hww.hardware;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import org.firstinspires.ftc.robotcore.external.navigation.Rotation;
import org.junit.jupiter.api.Test;
import org.mockito.InOrder;

import java.util.Collections;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

class HardwareAndHubTest {
    @Test
    void analogEncoderResetHandlesSmallDownwardNoiseWithout360Jump() {
        AnalogInput raw = mock(AnalogInput.class);
        when(raw.getMaxVoltage()).thenReturn(3.3);
        double[] volts = {1.65}; // 180 deg
        when(raw.getVoltage()).thenAnswer(inv -> volts[0]);

        SmartAnalogInput input = new SmartAnalogInput(raw, "enc");
        input.setCachingStrategy(Caching.Strategy.ALWAYS_UPDATE);
        AnalogEncoder encoder = new AnalogEncoder(input);

        encoder.reset();
        // Tiny downward noise (equivalent to -0.5 deg) wraps getAngle() to ~359.5 deg
        volts[0] = 1.65 - (0.5 / 360.0) * 3.3;
        assertEquals(-0.5, encoder.getTotalAngle(), 1e-3);
    }

    @Test
    void velocityUnwrapperRecoversToZeroWhenFastMotorStops() {
        AtomicLong nanos = new AtomicLong(0);
        VelocityUnwrapper unwrapper = new VelocityUnwrapper(nanos::get);

        // Spin at 200,000 ticks/s (above FIVE_WRAPS / 2 = 163,840) to populate all 3 median slots
        unwrapper.observe(0);
        nanos.addAndGet(10_000_000L);
        unwrapper.observe(2_000);
        nanos.addAndGet(10_000_000L);
        unwrapper.observe(4_000);
        nanos.addAndGet(10_000_000L);
        unwrapper.observe(6_000);

        // Motor stops abruptly; 3 stationary windows (50 ms each) flush old estimates
        nanos.addAndGet(60_000_000L);
        unwrapper.observe(6_000);
        nanos.addAndGet(60_000_000L);
        unwrapper.observe(6_000);
        nanos.addAndGet(60_000_000L);
        unwrapper.observe(6_000);

        assertEquals(0.0, unwrapper.correct(0), 1e-6);
    }

    @Test
    void hubPositionControlFloorsToleranceTicksAndResendsPowerAfterHubReset() {
        DcMotorEx raw = mockMotor();
        when(raw.getMode()).thenReturn(DcMotor.RunMode.RUN_TO_POSITION);
        SmartMotor motor = new SmartMotor(raw, "lift", () -> 1L);

        // 0.7 ticks tolerance must floor to 0 ticks on the hub (not round up to 1)
        HubPositionControl control = motor.hubPositionControl()
                .unitsPerTick(1.0)
                .tolerance(0.7)
                .maxPower(0.8)
                .build();

        control.setTarget(100);
        control.update();
        verify(raw).setTargetPositionTolerance(0);
        verify(raw, times(1)).setPower(0.8);

        motor.resetHubCount();
        control.update();
        verify(raw, times(2)).setPower(0.8);
    }

    @Test
    void hubVelocityControlZeroesPowerBeforeModeSwitchAndResumesAfterHubReset() {
        DcMotorEx raw = mockMotor();
        when(raw.getMode()).thenReturn(DcMotor.RunMode.RUN_USING_ENCODER);
        SmartMotor motor = new SmartMotor(raw, "shooter", () -> 1L);

        HubVelocityControl control = motor.hubVelocityControl()
                .unitsPerTick(1.0)
                .tolerance(20)
                .build();

        control.setTarget(1000);
        control.update();
        verify(raw, times(1)).setVelocity(1000);

        motor.resetHubCount();
        control.update();
        verify(raw, times(2)).setVelocity(1000);

        reset(raw);
        control.disable();
        InOrder order = inOrder(raw);
        order.verify(raw).setPower(0);
        order.verify(raw).setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Test
    void smartServoInvalidatesCacheOnDirectionAndScaleRange() {
        Servo raw = mock(Servo.class);
        when(raw.getPosition()).thenReturn(0.2, 0.8);
        SmartServo servo = new SmartServo(raw, "claw");

        assertEquals(0.2, servo.getPosition(), 1e-9);
        servo.setDirection(Servo.Direction.REVERSE);
        assertEquals(0.8, servo.getPosition(), 1e-9);
    }

    @Test
    void hardwareCacheRejectsNullStrategyAndDeviceNotFoundGivesFriendlyHint() {
        HardwareCache<Integer> cache = new HardwareCache<>(() -> 1);
        assertThrows(NullPointerException.class, () -> cache.setStrategy(null));

        HardwareMap map = mock(HardwareMap.class);
        DcMotorEx motor = mock(DcMotorEx.class);
        when(map.getAll(DcMotorEx.class)).thenReturn(Collections.singletonList(motor));
        when(map.getNamesOf(motor)).thenReturn(Collections.singleton("intake"));

        DeviceNotFoundException ex = DeviceNotFoundException.forName(map, DcMotorEx.class, "Intake");
        assertTrue(ex.getMessage().contains("No motor named \"Intake\""));
        assertTrue(ex.getMessage().contains("Did you mean \"intake\"?"));
    }

    private static DcMotorEx mockMotor() {
        DcMotorEx raw = mock(DcMotorEx.class);
        MotorConfigurationType type = mock(MotorConfigurationType.class);
        when(type.getOrientation()).thenReturn(Rotation.CW);
        when(raw.getMotorType()).thenReturn(type);
        when(raw.getDirection()).thenReturn(DcMotorSimple.Direction.FORWARD);
        return raw;
    }
}
