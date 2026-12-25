package org.firstinspires.ftc.teamcode.examples;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import dev.cjomaa.hww.core.Display;
import dev.cjomaa.hww.core.SmartGamepad;
import dev.cjomaa.hww.hardware.Hardware;
import dev.cjomaa.hww.hardware.PositionControl;
import dev.cjomaa.hww.hardware.Travel;
import dev.cjomaa.hww.hardware.controllers.PID;
import dev.cjomaa.hww.hardware.gobilda.GoBilda;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Option C — Tier 2 (Mechanisms Without Commands):
 * Layers on {@link PositionControl} + {@link GoBilda} gearing math in a plain {@code while} loop.
 * Students get inches, PID, travel clamping, and manual override without having to learn
 * {@code Scheduler}, {@code Command}, or {@code Action} yet.
 */
@Disabled
@TeleOp(name = "Example: Option C — Tier 2 Mechanism TeleOp")
public class Tier2MechanismTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() {
        try (Hardware hw = new Hardware(hardwareMap);
             Display display = Display.create(telemetry)) {

            SmartGamepad operator = new SmartGamepad(gamepad2);
            PositionControl lift = hw.motor("lift").positionControl()
                    .unitsPerTick(GoBilda.yellowJacket(312)
                            .spool(1.5, DistanceUnit.INCH).inchesPerTick())
                    .controller(PID.builder().kP(0.12).build())
                    .travel(Travel.clamped(0, 30))
                    .tolerance(0.25)
                    .build();
            lift.resetPosition(0);

            display.show("Height", lift::getPosition, "in");
            display.show("Target", lift::getTarget, "in");

            waitForStart();
            while (opModeIsActive()) {
                hw.invalidateCaches();
                operator.update();

                if (operator.yPressed()) lift.setTarget(28);
                if (operator.dpadDownPressed()) lift.setTarget(0);

                // Simple manual override when the stick moves, holding position on release.
                if (Math.abs(operator.leftStickY) > 0.1) {
                    lift.setManualPower(-operator.leftStickY);
                } else if (lift.isManual()) {
                    lift.holdCurrentPosition();
                }

                hw.updateControls();
                display.update();
            }
        }
    }
}
