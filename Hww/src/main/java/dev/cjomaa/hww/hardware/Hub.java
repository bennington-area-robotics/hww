package dev.cjomaa.hww.hardware;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.commands.core.LynxFirmwareVersionManager;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.hardware.rev.RevTouchSensor;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.AnalogInputController;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotorController;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannelController;
import com.qualcomm.robotcore.hardware.DigitalChannelImpl;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchDevice;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.configuration.ConfigurationType;
import com.qualcomm.robotcore.hardware.configuration.ConfigurationTypeManager;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.I2cDeviceConfigurationType;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.ServoConfigurationType;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.UserConfigurationType;
import dev.cjomaa.hww.hardware.ConfiguredPorts.Kind;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.Iterator;
import java.util.List;
import java.util.Map;
import java.util.Objects;

/**
 * Provides access to a REV Control Hub or Expansion Hub by port number. Port ranges match the robot
 * configuration screen (motors 0–3, servos 0–5, analog 0–3, digital 0–7, I2C buses 0–3).
 * <p>
 * Configured ports resolve to the same wrapper as the name-based lookup on {@link Hardware}, preserving the
 * configured device type. For unconfigured ports, HWW creates the device on first access.
 * <ul>
 * <li>Motors use the SDK's unspecified motor type and generic gains for
 * {@link SmartMotor#hubPositionControl()} and {@link SmartMotor#hubVelocityControl()}. To customize the
 * gains, set them on the control builder or set the motor type with {@code getRaw().setMotorType(...)}.</li>
 * <li>Color sensors default to {@code RevColorSensorV3} unless the lookup specifies another driver.</li>
 * </ul>
 * Repeated lookups of the same device return the original wrapper. Later arguments do not reconfigure it.
 * Vendor-specific wrappers can use these devices directly, as in {@code Rev.potentiometer(hub.analog(1))}.
 */
public final class Hub {
    private final Hardware hardware;
    private final HardwareMap hardwareMap;
    private final ConfiguredPorts configuredPorts;
    private final LynxModule module;
    private final String name;
    private final boolean controlHub;
    private final Map<Port, Class<? extends Device>> claimedPorts = new HashMap<>();

    Hub(Hardware hardware, HardwareMap hardwareMap, ConfiguredPorts configuredPorts, LynxModule module,
        boolean controlHub) {
        this.hardware = hardware;
        this.hardwareMap = hardwareMap;
        this.configuredPorts = configuredPorts;
        this.module = module;
        this.controlHub = controlHub;
        Iterator<String> names = hardwareMap.getNamesOf(module).iterator();
        this.name = names.hasNext() ? names.next() : (controlHub ? "Control Hub" : "Expansion Hub");
    }

    /** @return the hub's name in the robot configuration, e.g. "Control Hub" or "Expansion Hub 2". */
    public String getName() {
        return name;
    }

    public boolean isControlHub() {
        return controlHub;
    }

    /** @return the SDK module, for bulk caching, LED color, or raw Lynx commands. */
    public LynxModule getModule() {
        return module;
    }

    public SmartMotor motor(int port) {
        String configured = configuredName(Kind.MOTOR, port);
        if (configured != null) {
            return hardware.motor(configured);
        }
        return hardware.obtain(SmartMotor.class, new Port(Kind.MOTOR, port), () -> new SmartMotor(
                new DcMotorImplEx(controller(DcMotorController.class), port,
                        DcMotorSimple.Direction.FORWARD, MotorConfigurationType.getUnspecifiedMotorType()),
                label(Kind.MOTOR, port)));
    }

    /**
     * Returns the independent encoder on this motor port. Its direction and zero are independent of the
     * motor's settings. A configured port shares its {@link SmartEncoder} with
     * {@code hardware.encoder(name)}. For an encoder that follows the motor, use
     * {@code motor(port).getEncoder()}.
     */
    public SmartEncoder encoder(int port) {
        return motor(port).separateEncoder();
    }

    /**
     * The motors on these ports as one {@link MotorGroup}, measured by the first port's encoder
     * unless {@link MotorGroup#averaged()}. For a group across two hubs, use {@link MotorGroup#of}.
     */
    public MotorGroup motors(int firstPort, int... otherPorts) {
        SmartMotor[] others = new SmartMotor[otherPorts.length];
        for (int i = 0; i < otherPorts.length; i++) {
            others[i] = motor(otherPorts[i]);
        }
        return MotorGroup.of(motor(firstPort), others);
    }

    public SmartServo servo(int port) {
        String configured = configuredName(Kind.SERVO, port);
        if (configured != null) {
            return hardware.servo(configured);
        }
        Port key = checkPortType(Kind.SERVO, port, SmartServo.class);
        SmartServo servo = hardware.obtain(SmartServo.class, key, () -> new SmartServo(
                new ServoImplEx(controller(ServoControllerEx.class), port,
                        ServoConfigurationType.getStandardServoType()),
                label(Kind.SERVO, port)));
        claimedPorts.put(key, SmartServo.class);
        return servo;
    }

    public SmartCRServo crServo(int port) {
        String configured = configuredName(Kind.SERVO, port);
        if (configured != null) {
            return hardware.crServo(configured);
        }
        Port key = checkPortType(Kind.SERVO, port, SmartCRServo.class);
        SmartCRServo crServo = hardware.obtain(SmartCRServo.class, key, () -> new SmartCRServo(
                new CRServoImplEx(controller(ServoControllerEx.class), port, DcMotorSimple.Direction.FORWARD,
                        (ServoConfigurationType) ConfigurationTypeManager.getInstance()
                                .userTypeFromClass(ConfigurationType.DeviceFlavor.SERVO, CRServo.class)),
                label(Kind.SERVO, port)));
        claimedPorts.put(key, SmartCRServo.class);
        return crServo;
    }

    /** The CR servos on these ports as one {@link CRServoGroup}. For a group across two hubs, use {@link CRServoGroup#of}. */
    public CRServoGroup crServos(int firstPort, int... otherPorts) {
        SmartCRServo[] others = new SmartCRServo[otherPorts.length];
        for (int i = 0; i < otherPorts.length; i++) {
            others[i] = crServo(otherPorts[i]);
        }
        return CRServoGroup.of(crServo(firstPort), others);
    }

    public SmartAnalogInput analog(int port) {
        String configured = configuredName(Kind.ANALOG, port);
        if (configured != null) {
            return hardware.analog(configured);
        }
        return hardware.obtain(SmartAnalogInput.class, new Port(Kind.ANALOG, port), () -> new SmartAnalogInput(
                new AnalogInput(controller(AnalogInputController.class), port),
                label(Kind.ANALOG, port)));
    }

    public SmartDigitalChannel digital(int port) {
        String configured = configuredName(Kind.DIGITAL, port);
        if (configured != null) {
            return hardware.digital(configured);
        }
        Port key = checkPortType(Kind.DIGITAL, port, SmartDigitalChannel.class);
        SmartDigitalChannel channel = hardware.obtain(SmartDigitalChannel.class, key, () -> new SmartDigitalChannel(
                new DigitalChannelImpl(controller(DigitalChannelController.class), port),
                label(Kind.DIGITAL, port)));
        claimedPorts.put(key, SmartDigitalChannel.class);
        return channel;
    }

    /**
     * REV touch sensors are read on the second pin of their connector, so a sensor plugged into
     * the 0-1 connector is port 1, the same as the robot configuration screen.
     */
    public SmartTouchSensor touchSensor(int port) {
        String configured = configuredName(Kind.DIGITAL, port);
        if (configured != null) {
            return hardware.touchSensor(configured);
        }
        Port key = checkPortType(Kind.DIGITAL, port, SmartTouchSensor.class);
        SmartTouchSensor sensor = hardware.obtain(SmartTouchSensor.class, key, () -> {
            RevTouchSensor raw = new RevTouchSensor(controller(DigitalChannelController.class), port);
            // Sets the pin to input, which the SDK only does for configured sensors.
            raw.resetDeviceConfigurationForOpMode();
            return new SmartTouchSensor(raw, label(Kind.DIGITAL, port));
        });
        claimedPorts.put(key, SmartTouchSensor.class);
        return sensor;
    }

    /**
     * @return the color sensor configured on this I2C bus, or a {@link RevColorSensorV3} if none is.
     */
    public SmartColorSensor colorSensor(int bus) {
        return colorSensor(bus, NormalizedColorSensor.class, RevColorSensorV3.class);
    }

    /**
     * @param sensorType the driver to create if nothing is configured on this bus, e.g. {@code RevColorSensorV3.class}.
     *                   If a sensor is configured there, it must be this type.
     */
    public SmartColorSensor colorSensor(int bus, Class<? extends NormalizedColorSensor> sensorType) {
        return colorSensor(bus, sensorType, sensorType);
    }

    private SmartColorSensor colorSensor(int bus, Class<? extends NormalizedColorSensor> requiredType,
                                         Class<? extends NormalizedColorSensor> typeToCreate) {
        Objects.requireNonNull(requiredType, "sensorType");
        Objects.requireNonNull(typeToCreate, "sensorType");
        String configured = configuredColorSensor(bus);
        if (configured != null) {
            SmartColorSensor sensor = hardware.colorSensor(configured);
            if (!requiredType.isInstance(sensor.getRaw())) {
                throw new IllegalArgumentException(String.format(
                        "%s I2C bus %d has \"%s\" configured as a %s, not a %s.",
                        name, bus, configured, sensor.getRaw().getClass().getSimpleName(),
                        requiredType.getSimpleName()));
            }
            return sensor;
        }
        SmartColorSensor sensor = hardware.obtain(SmartColorSensor.class, new Port(Kind.I2C, bus),
                () -> new SmartColorSensor(createI2cDevice(typeToCreate, bus), label(Kind.I2C, bus)));
        if (!requiredType.isInstance(sensor.getRaw())) {
            throw new IllegalArgumentException(String.format(
                    "%s I2C bus %d already has a %s, not a %s.",
                    name, bus, sensor.getRaw().getClass().getSimpleName(), requiredType.getSimpleName()));
        }
        return sensor;
    }

    @Override
    public String toString() {
        return name;
    }

    private String configuredName(Kind kind, int port) {
        checkPort(kind, port);
        List<String> names = configuredPorts.namesAt(name, kind, port);
        return names.isEmpty() ? null : names.get(0);
    }

    /** An I2C bus can hold several devices (the Control Hub's IMU sits on bus 0), so only color sensors count. */
    private String configuredColorSensor(int bus) {
        checkPort(Kind.I2C, bus);
        List<String> colorSensors = new ArrayList<>();
        for (String deviceName : configuredPorts.namesAt(name, Kind.I2C, bus)) {
            if (hardwareMap.tryGet(NormalizedColorSensor.class, deviceName) != null) {
                colorSensors.add(deviceName);
            }
        }
        if (colorSensors.size() > 1) {
            throw new IllegalStateException(String.format(
                    "%s I2C bus %d has several color sensors configured %s; use hardware.colorSensor(name) instead.",
                    name, bus, colorSensors));
        }
        return colorSensors.isEmpty() ? null : colorSensors.get(0);
    }

    private Port checkPortType(Kind kind, int port, Class<? extends Device> type) {
        Port key = new Port(kind, port);
        Class<? extends Device> existing = claimedPorts.get(key);
        if (existing != null && existing != type) {
            throw new IllegalStateException(String.format(
                    "%s is already in use as a %s, so it can't also be used as a %s.",
                    label(kind, port), existing.getSimpleName(), type.getSimpleName()));
        }
        return key;
    }

    private void checkPort(Kind kind, int port) {
        if (port < 0 || port >= kind.count) {
            throw new IllegalArgumentException(String.format(
                    "%s has no %s %d; valid ports are 0-%d.", name, kind.label, port, kind.count - 1));
        }
    }

    private String label(Kind kind, int port) {
        return name + " " + kind.label + " " + port;
    }

    /** The SDK registers each hub's controllers in the HardwareMap under the hub's own name. */
    private <C> C controller(Class<C> type) {
        C controller = hardwareMap.tryGet(type, name);
        if (controller == null) {
            throw new DeviceNotFoundException(String.format("%s has no %s.", name, type.getSimpleName()));
        }
        return controller;
    }

    /** Creates an I2C driver on this hub the same way the SDK does for a configured device. */
    private <T extends HardwareDevice> T createI2cDevice(Class<T> type, int bus) {
        UserConfigurationType configType = ConfigurationTypeManager.getInstance()
                .userTypeFromClass(ConfigurationType.DeviceFlavor.I2C, type);
        if (!(configType instanceof I2cDeviceConfigurationType)) {
            throw new IllegalArgumentException(type.getSimpleName() + " is not an I2C sensor driver known to the SDK.");
        }

        String label = label(Kind.I2C, bus);
        List<HardwareDevice> instances = ((I2cDeviceConfigurationType) configType).createInstances(() -> {
            I2cDeviceSynchSimple client = LynxFirmwareVersionManager.createLynxI2cDeviceSynch(hardwareMap.appContext,
                    module, bus);
            client.setUserConfiguredName(label);
            return client;
        });

        for (HardwareDevice instance : instances) {
            if (type.isInstance(instance)) {
                hardware.onClose(label, instance::close);
                if (instance instanceof I2cDeviceSynchDevice) {
                    // Configured sensors get this from the HardwareMap on first lookup.
                    ((I2cDeviceSynchDevice<?>) instance).initialize();
                }
                return type.cast(instance);
            }
        }
        throw new IllegalStateException("The SDK could not create a " + type.getSimpleName() + " on " + label + ".");
    }

    /** Registry key for a device on an unconfigured port. */
    private final class Port {
        private final Kind kind;
        private final int number;

        Port(Kind kind, int number) {
            this.kind = kind;
            this.number = number;
        }

        private Hub hub() {
            return Hub.this;
        }

        @Override
        public boolean equals(Object obj) {
            if (!(obj instanceof Port)) {
                return false;
            }
            Port other = (Port) obj;
            return hub() == other.hub() && kind == other.kind && number == other.number;
        }

        @Override
        public int hashCode() {
            return Objects.hash(System.identityHashCode(Hub.this), kind, number);
        }
    }
}
