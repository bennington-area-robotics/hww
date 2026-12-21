package dev.cjomaa.hww.hardware;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;

import java.util.Set;
import java.util.TreeSet;

/**
 * Indicates that a hardware lookup found no matching device or hub.
 */
public class DeviceNotFoundException extends RuntimeException {
    public DeviceNotFoundException(String message) {
        super(message);
    }

    /**
     * Identifies a type mismatch for an existing name. For a missing name, lists the configured devices of
     * the requested type.
     */
    static DeviceNotFoundException forName(HardwareMap hardwareMap, Class<?> type, String name) {
        String requested = friendlyName(type);
        HardwareDevice other = hardwareMap.tryGet(HardwareDevice.class, name);
        if (other != null) {
            return new DeviceNotFoundException(String.format(
                    "\"%s\" is configured as a %s, not a %s.",
                    name, friendlyName(other.getClass()), requested));
        }

        Set<String> names = new TreeSet<>();
        for (Object device : hardwareMap.getAll(type)) {
            if (device instanceof HardwareDevice) {
                names.addAll(hardwareMap.getNamesOf((HardwareDevice) device));
            }
        }
        String hint = "";
        for (String configured : names) {
            if (configured.equalsIgnoreCase(name)) {
                hint = String.format(" Did you mean \"%s\"?", configured);
                break;
            }
        }
        return new DeviceNotFoundException(String.format(
                "No %s named \"%s\" in the active robot configuration.%s Configured %s devices: %s",
                requested, name, hint, requested, names.isEmpty() ? "none" : names));
    }

    private static String friendlyName(Class<?> type) {
        if (DcMotorEx.class.isAssignableFrom(type) || DcMotor.class.isAssignableFrom(type)) {
            return "motor";
        }
        if (CRServo.class.isAssignableFrom(type)) {
            return "CR servo";
        }
        if (Servo.class.isAssignableFrom(type)) {
            return "servo";
        }
        if (NormalizedColorSensor.class.isAssignableFrom(type)) {
            return "color sensor";
        }
        if (AnalogInput.class.isAssignableFrom(type)) {
            return "analog input";
        }
        if (TouchSensor.class.isAssignableFrom(type)) {
            return "touch sensor";
        }
        if (DigitalChannel.class.isAssignableFrom(type)) {
            return "digital channel";
        }
        if (CameraName.class.isAssignableFrom(type)) {
            return "camera";
        }
        if (Limelight3A.class.isAssignableFrom(type)) {
            return "Limelight";
        }
        return type.getSimpleName();
    }
}
