package dev.cjomaa.hww.hardware;

import dev.cjomaa.hww.utilities.Direction;

import java.util.Objects;

/**
 * Measures shaft angle from a voltage that varies linearly over one revolution. Readings are in encoder
 * degrees. For geared mechanisms, {@code Gearing.encoder(360)} converts these readings to mechanism units.
 * <pre>{@code
 * AnalogEncoder steer = new AnalogEncoder(hardware.controlHub().analog(0));
 * steer.setVoltageRange(0.02, 3.28);   // if it doesn't quite reach 0 V and 3.3 V
 * steer.reset();                       // the current position reads 0°
 *
 * // On the mechanism itself: absolute, and Travel.continuous() handles the 0/360 seam
 * crServo.positionControl(steer::getAngle).travel(Travel.continuous())...
 *
 * // Geared to the mechanism (on the 20-tooth side of a 20 -> 60 stage): count turns, and tell the
 * // control the scale, as with any encoder
 * motor.positionControl(armEncoder::getTotalAngle)
 *      .unitsPerTick(Gearing.encoder(360).stage(20, 60).degreesPerTick())...
 * }</pre>
 * <p>
 * <b>Starting position.</b> The voltage identifies an angle within one encoder turn. With a 20-to-60
 * reduction, that spans 120° of mechanism travel. If several starting positions can produce the same
 * voltage, the mechanism needs a known starting range or a homing step.
 * <p>
 * <b>Counting turns.</b> {@link #getTotalAngle()} tracks full turns across the 0°/360° boundary. The encoder
 * must rotate less than half a turn between readings to preserve the count.
 * <p>
 * <b>Combining sensors.</b> {@code PositionControl.Builder.absolute} can initialize a quadrature encoder's
 * position from this sensor and correct drift over time. Both sensors must count in the same direction.
 * <p>
 * This wrapper uses the input's unfiltered voltage. Averaging 3.3 V and 0 V at the wrap boundary would
 * produce a false 180° reading. Share one instance per physical encoder to keep the offset and turn count
 * consistent.
 */
public class AnalogEncoder extends Device {
    private final SmartAnalogInput input;
    private double minVoltage;
    private double maxVoltage;
    private double offset;
    private Direction direction = Direction.FORWARD;

    private double lastAngle = Double.NaN;
    private int turns;

    /** An encoder whose voltage runs from 0 V to the port's maximum (3.3 V on a REV hub) over one turn. */
    public AnalogEncoder(SmartAnalogInput input) {
        super(Objects.requireNonNull(input, "input").getName());
        this.input = input;
        this.minVoltage = 0;
        this.maxVoltage = input.getMaxVoltage();
        // Count turns every loop, so they're tracked even when nothing reads the angle.
        Hardware owner = input.getOwner();
        if (owner != null) {
            owner.register(this::getTotalAngle);
        }
    }

    public SmartAnalogInput getInput() {
        return input;
    }

    /**
     * Sets the voltages at the start and end of a turn, for encoders that don't use the port's full
     * 0-3.3 V, such as one that stops a little short or one whose output only reaches about 1 V.
     * Measure them by turning it slowly through the seam and noting the lowest and highest
     * {@link #getVoltage()}. Restarts the turn count.
     */
    public void setVoltageRange(double minVoltage, double maxVoltage) {
        if (!Double.isFinite(minVoltage) || !Double.isFinite(maxVoltage) || !(minVoltage < maxVoltage)) {
            throw new IllegalArgumentException("minVoltage must be finite and less than maxVoltage");
        }
        this.minVoltage = minVoltage;
        this.maxVoltage = maxVoltage;
        restartTurnCount();
    }

    /** Which way counts up. Restarts the turn count. */
    public void setDirection(Direction direction) {
        if (direction == null) {
            throw new IllegalArgumentException("direction cannot be null");
        }
        this.direction = direction;
        restartTurnCount();
    }

    public Direction getDirection() {
        return direction;
    }

    /** Degrees added to the angle, e.g. to make the mechanism's zero read 0. Restarts the turn count. */
    public void setOffset(double offset) {
        if (!Double.isFinite(offset)) {
            throw new IllegalArgumentException("offset must be finite, not " + offset);
        }
        this.offset = offset;
        restartTurnCount();
    }

    public double getOffset() {
        return offset;
    }

    /** Makes the current position read 0, and the total angle 0. */
    public void reset() {
        offset = 0;
        offset = -getAngle();
        turns = 0;
        lastAngle = 0;
    }

    /** Removes the offset. Restarts the turn count. */
    public void clearOffset() {
        setOffset(0);
    }

    /** @return the angle within one turn, from 0 up to 360 degrees, with the direction and offset applied. */
    public double getAngle() {
        return wrap(direction.toSignum() * getRawAngle() + offset);
    }

    /**
     * @return the angle equivalent to {@link #getAngle()} nearest {@code reference}, in degrees. For
     * example, {@code getAngleNear(0)} maps 350° to -10°. The midpoint of the mechanism's travel can serve
     * as the reference when the range spans less than one encoder turn.
     */
    public double getAngleNear(double reference) {
        return reference + wrap(getAngle() - reference + 180) - 180;
    }

    /**
     * @return the angle counting whole turns, so it keeps going past 360 (and below 0). Starts within
     * one turn of 0 when first read, and from 0 after {@link #reset()}.
     */
    public double getTotalAngle() {
        double angle = getAngle();
        if (!Double.isNaN(lastAngle)) {
            double change = angle - lastAngle;
            if (change > 180) {
                turns--;
            } else if (change < -180) {
                turns++;
            }
        }
        lastAngle = angle;
        return turns * 360 + angle;
    }

    /** @return the angle from the voltage alone, from 0 up to 360 degrees, before direction and offset. */
    public double getRawAngle() {
        return wrap((getVoltage() - minVoltage) / (maxVoltage - minVoltage) * 360);
    }

    /** @return the unfiltered voltage this encoder reads. */
    public double getVoltage() {
        return input.getRawVoltage();
    }

    private void restartTurnCount() {
        lastAngle = Double.NaN;
        turns = 0;
    }

    private static double wrap(double degrees) {
        double wrapped = degrees % 360;
        if (wrapped < 0) {
            wrapped += 360;
        }
        // -1e-14 % 360 + 360 rounds to 360 itself.
        return wrapped >= 360 ? 0 : wrapped;
    }
}
