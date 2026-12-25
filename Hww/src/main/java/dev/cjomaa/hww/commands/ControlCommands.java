package dev.cjomaa.hww.commands;

import dev.cjomaa.hww.hardware.HubPositionControl;
import dev.cjomaa.hww.hardware.HubVelocityControl;
import dev.cjomaa.hww.hardware.PositionControl;
import dev.cjomaa.hww.hardware.VelocityControl;

import java.util.function.DoubleSupplier;

/**
 * Tier 3 bridge that wraps Tier 2 mechanism controls into {@link Command}s without forcing the
 * hardware/controls layer to depend on the command scheduler.
 * <pre>{@code
 * import static dev.cjomaa.hww.commands.Commands.*;
 * import static dev.cjomaa.hww.commands.ControlCommands.*;
 *
 * Command score = sequence(moveTo(lift, 28), claw::open, waitSeconds(0.3), moveTo(lift, 0));
 * }</pre>
 */
public final class ControlCommands {
    private ControlCommands() {
    }

    public static Command moveTo(PositionControl control, double target) {
        return Command.build()
                .onStart(() -> control.setTarget(target))
                .doneWhen(() -> !control.isManual() && !control.isBusy())
                .requires(control);
    }

    public static Command manualPower(PositionControl control, DoubleSupplier power) {
        return Command.build()
                .onUpdate(() -> control.setManualPower(power.getAsDouble()))
                .onEnd(interrupted -> {
                    if (control.isManual()) {
                        control.holdCurrentPosition();
                    }
                })
                .requires(control);
    }

    public static Command moveTo(HubPositionControl control, double target) {
        return Command.build()
                .onStart(() -> control.setTarget(target))
                .doneWhen(() -> !control.isManual() && !control.isBusy())
                .requires(control);
    }

    public static Command manualPower(HubPositionControl control, DoubleSupplier power) {
        return Command.build()
                .onUpdate(() -> control.setManualPower(power.getAsDouble()))
                .onEnd(interrupted -> {
                    if (control.isManual()) {
                        control.holdCurrentPosition();
                    }
                })
                .requires(control);
    }

    public static Command spinUpTo(VelocityControl control, double speed) {
        return Command.build()
                .onStart(() -> control.setTarget(speed))
                .doneWhen(() -> !control.isBusy())
                .requires(control);
    }

    public static Command spinDown(VelocityControl control) {
        return spinUpTo(control, 0);
    }

    public static Command spinUpTo(HubVelocityControl control, double speed) {
        return Command.build()
                .onStart(() -> control.setTarget(speed))
                .doneWhen(() -> !control.isBusy())
                .requires(control);
    }

    public static Command spinDown(HubVelocityControl control) {
        return spinUpTo(control, 0);
    }
}
