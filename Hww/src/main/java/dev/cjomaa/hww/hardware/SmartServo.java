package dev.cjomaa.hww.hardware;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;

/**
 * Positional servo with a configurable direction and range. {@link #setPosition(double)} takes a value from
 * 0 to 1. {@link #getPosition()} reports the cached command. The servo provides no measured position through
 * this API.
 */
public class SmartServo extends Device implements Servo, WrappedDevice<Servo> {
    private final Servo baseServo;

    private final HardwareCache<Double> positionCache;

    SmartServo(Servo baseServo, String configName) {
        super(configName);
        this.baseServo = baseServo;
        this.positionCache = cache(baseServo::getPosition);
    }

    @Override
    public Servo getRaw() {
        return baseServo;
    }

    /**
     * @return the SDK controller for this servo
     * @see #getPortNumber()
     */
    @Override
    public ServoController getController() {
        return baseServo.getController();
    }

    /**
     * @return this servo's port on its controller
     * @see #getController()
     */
    @Override
    public int getPortNumber() {
        return baseServo.getPortNumber();
    }

    /**
     * Sets the direction of increasing logical position.
     * @see #getDirection()
     */
    @Override
    public void setDirection(Direction direction) {
        baseServo.setDirection(direction);
        positionCache.invalidateCache();
    }

    /**
     * @return the servo's logical direction
     * @see #setDirection(Direction)
     */
    @Override
    public Direction getDirection() {
        return baseServo.getDirection();
    }

    /**
     * Sends a position command and invalidates the cached position. Motion requires PWM output to be
     * enabled.
     * @param position fraction of the configured range from 0 to 1
     * @see ServoController#pwmEnable()
     * @see #getPosition()
     */
    @Override
    public void setPosition(double position) {
        baseServo.setPosition(position);
        positionCache.invalidateCache();
    }

    /**
     * @return the cached logical position last commanded through the SDK, or {@code Double.NaN} if unknown.
     * This value cannot confirm that the servo has reached the target.
     * @see #setPosition(double)
     */
    @Override
    public double getPosition() {
        return positionCache.read();
    }

    /**
     * Maps the logical range [0, 1] onto a portion of the servo's full range. For example,
     * {@code scaleRange(0.2, 0.8)} maps {@code setPosition(0.25)} to 0.35 in the forward direction. Each
     * call replaces the previous limits. {@code scaleRange(0, 1)} restores the full range.
     * @param min lower limit as a fraction of full travel
     * @param max upper limit as a fraction of full travel
     * @see #setPosition(double)
     */
    @Override
    public void scaleRange(double min, double max) {
        baseServo.scaleRange(min, max);
        positionCache.invalidateCache();
    }

    /**
     * @return the device manufacturer reported by the SDK
     */
    @Override
    public Manufacturer getManufacturer() {
        return baseServo.getManufacturer();
    }

    /**
     * @return the SDK product name. For the configuration name or port description, see {@link #getName()}.
     */
    @Override
    public String getDeviceName() {
        return baseServo.getDeviceName();
    }

    /**
     * @return the SDK description of the device connection
     */
    @Override
    public String getConnectionInfo() {
        return baseServo.getConnectionInfo();
    }

    /**
     * @return the device version reported by the SDK
     */
    @Override
    public int getVersion() {
        return baseServo.getVersion();
    }

    /**
     * Restores the underlying device's SDK settings for a new opmode.
     */
    @Override
    public void resetDeviceConfigurationForOpMode() {
        baseServo.resetDeviceConfigurationForOpMode();
        positionCache.invalidateCache();
    }

    /**
     * Closes the underlying SDK device.
     */
    @Override
    public void close() {
        baseServo.close();
    }
}
