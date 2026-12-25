package dev.cjomaa.hww.hardware;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.hardware.configuration.LynxConstants;
import com.qualcomm.robotcore.util.RobotLog;
import dev.cjomaa.hww.utilities.Pose;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

import java.util.AbstractMap;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.function.Supplier;

/**
 * Slimmed-down device registry for one opmode run (Option A).
 * <p>
 * Keeps HWW's core value — manual bulk caching across all REV hubs, battery monitoring, cached
 * device wrappers, and automatic control updates — while dropping internal-SDK XML config parsing
 * ({@code ConfiguredPorts} / unconfigured {@code Hub} ports) and USB network-interface scanning
 * for Limelight. Every device comes from the active Robot Configuration by name.
 */
public class Hardware {
    private static final String TAG = "Hardware";

    private final HardwareMap hardwareMap;
    private final List<LynxModule> modules;
    private final LynxModule primaryHub;
    private final Map<DeviceKey, Device> devices = new HashMap<>();
    private final List<Caching> caches = new ArrayList<>();
    private final List<Map.Entry<String, Runnable>> closeActions = new ArrayList<>();
    private final List<Updatable> controls = new ArrayList<>();
    private final BatteryMonitor battery = new BatteryMonitor(this::readBatteryVoltage, System::nanoTime);
    private long loop;

    public Hardware(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        List<LynxModule> found = new ArrayList<>(hardwareMap.getAll(LynxModule.class));
        for (LynxModule module : found) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        this.modules = Collections.unmodifiableList(found);
        this.primaryHub = findPrimaryHub(found);
    }

    /** @return the SDK hardware map, for libraries that need one, e.g. Pedro's {@code Constants.create(hardware.getHardwareMap())}. */
    public HardwareMap getHardwareMap() {
        return hardwareMap;
    }

    // ---------------------------------------------------------------------------------------------
    // Devices by robot configuration name
    // ---------------------------------------------------------------------------------------------

    public SmartMotor motor(String name) {
        return obtain(SmartMotor.class, name, () -> new SmartMotor(lookup(DcMotorEx.class, name), name));
    }

    public SmartEncoder encoder(String name) {
        return motor(name).separateEncoder();
    }

    public MotorGroup motors(String firstName, String... otherNames) {
        SmartMotor[] others = new SmartMotor[otherNames.length];
        for (int i = 0; i < otherNames.length; i++) {
            others[i] = motor(otherNames[i]);
        }
        return MotorGroup.of(motor(firstName), others);
    }

    public SmartServo servo(String name) {
        return obtain(SmartServo.class, name, () -> new SmartServo(lookup(Servo.class, name), name));
    }

    public SmartCRServo crServo(String name) {
        return obtain(SmartCRServo.class, name, () -> new SmartCRServo(lookup(CRServo.class, name), name));
    }

    public CRServoGroup crServos(String firstName, String... otherNames) {
        SmartCRServo[] others = new SmartCRServo[otherNames.length];
        for (int i = 0; i < otherNames.length; i++) {
            others[i] = crServo(otherNames[i]);
        }
        return CRServoGroup.of(crServo(firstName), others);
    }

    public SmartAnalogInput analog(String name) {
        return obtain(SmartAnalogInput.class, name, () -> new SmartAnalogInput(lookup(AnalogInput.class, name), name));
    }

    public SmartDigitalChannel digital(String name) {
        return obtain(SmartDigitalChannel.class, name,
                () -> new SmartDigitalChannel(lookup(DigitalChannel.class, name), name));
    }

    public SmartTouchSensor touchSensor(String name) {
        return obtain(SmartTouchSensor.class, name, () -> new SmartTouchSensor(lookup(TouchSensor.class, name), name));
    }

    public SmartColorSensor colorSensor(String name) {
        return obtain(SmartColorSensor.class, name,
                () -> new SmartColorSensor(lookup(NormalizedColorSensor.class, name), name));
    }

    public SmartCamera camera(String name, Pose pose) {
        return obtain(SmartCamera.class, name,
                () -> new SmartCamera(lookup(CameraName.class, name), name, pose, this::onClose));
    }

    public SmartLimelight3A limelight(String name) {
        return obtain(SmartLimelight3A.class, name, () -> {
            SmartLimelight3A limelight = new SmartLimelight3A(name, lookup(Limelight3A.class, name));
            onClose(name, limelight::stopBackgroundWork);
            return limelight;
        });
    }

    /** Returns an SDK device directly from the hardware map, without an HWW wrapper. */
    public <T> T raw(Class<T> type, String name) {
        return lookup(type, name);
    }

    // ---------------------------------------------------------------------------------------------
    // Caching and lifecycle
    // ---------------------------------------------------------------------------------------------

    public void invalidateCaches() {
        battery.update();
        for (LynxModule module : modules) {
            module.clearBulkCache();
        }
        loop++;
        caches.forEach(Caching::invalidateCache);
    }

    long getLoop() {
        return loop;
    }

    public double getBatteryVoltage() {
        return battery.getVoltage();
    }

    public void setBatteryReadIntervalMs(long intervalMs) {
        battery.setIntervalMs(intervalMs);
    }

    private double readBatteryVoltage() {
        return primaryHub == null ? Double.NaN : primaryHub.getInputVoltage(VoltageUnit.VOLTS);
    }

    public void updateControls() {
        for (Updatable control : controls) {
            control.update();
        }
    }

    public void setCachingStrategy(Caching.Strategy strategy) {
        caches.forEach(caching -> caching.setStrategy(strategy));
    }

    public void close() {
        for (Map.Entry<String, Runnable> action : closeActions) {
            try {
                action.getValue().run();
            } catch (RuntimeException e) {
                RobotLog.ww(TAG, e, "Failed to clean up %s", action.getKey());
            }
        }
        closeActions.clear();
    }

    // ---------------------------------------------------------------------------------------------
    // Internals
    // ---------------------------------------------------------------------------------------------

    <T extends Device> T obtain(Class<T> type, Object id, Supplier<? extends T> factory) {
        DeviceKey key = new DeviceKey(type, id);
        Device existing = devices.get(key);
        if (existing != null) {
            return type.cast(existing);
        }
        T device = factory.get();
        device.setOwner(this);
        devices.put(key, device);
        caches.addAll(device.getCaches());
        return device;
    }

    void register(Updatable control) {
        controls.add(control);
    }

    void onClose(String label, Runnable action) {
        closeActions.add(new AbstractMap.SimpleImmutableEntry<>(label, action));
    }

    private <T> T lookup(Class<T> type, String name) {
        Objects.requireNonNull(name, "device name");
        T device = hardwareMap.tryGet(type, name);
        if (device == null) {
            throw DeviceNotFoundException.forName(hardwareMap, type, name);
        }
        return device;
    }

    private static LynxModule findPrimaryHub(List<LynxModule> modules) {
        for (LynxModule module : modules) {
            if (LynxConstants.isEmbeddedSerialNumber(module.getSerialNumber())) {
                return module;
            }
        }
        for (LynxModule module : modules) {
            if (module.isParent()) {
                return module;
            }
        }
        return modules.isEmpty() ? null : modules.get(0);
    }

    private static final class DeviceKey {
        private final Class<?> type;
        private final Object id;

        private DeviceKey(Class<?> type, Object id) {
            this.type = type;
            this.id = id;
        }

        @Override
        public boolean equals(Object obj) {
            if (!(obj instanceof DeviceKey)) {
                return false;
            }
            DeviceKey other = (DeviceKey) obj;
            return type.equals(other.type) && id.equals(other.id);
        }

        @Override
        public int hashCode() {
            return Objects.hash(type, id);
        }
    }
}
