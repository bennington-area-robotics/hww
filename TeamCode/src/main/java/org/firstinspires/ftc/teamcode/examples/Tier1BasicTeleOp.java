package org.firstinspires.ftc.teamcode.examples;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import dev.cjomaa.hww.core.Display;
import dev.cjomaa.hww.core.SmartGamepad;
import dev.cjomaa.hww.hardware.Hardware;
import dev.cjomaa.hww.hardware.SmartMotor;
import dev.cjomaa.hww.hardware.SmartServo;

/**
 * Option C — Tier 1 (Day-1 Freshman TeleOp):
 * Use only the building blocks you want — bulk-cached {@link Hardware}, in-place {@link SmartGamepad},
 * and {@link Display} — inside a completely standard FTC {@link LinearOpMode}. Zero framework runtime,
 * zero controls, zero commands.
 */
@Disabled
@TeleOp(name = "Example: Option C — Tier 1 Basic TeleOp")
public class Tier1BasicTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() {
        try (Hardware hw = new Hardware(hardwareMap);
             Display display = Display.create(telemetry)) {

            SmartGamepad driver = new SmartGamepad(gamepad1);
            SmartMotor intake = hw.motor("intake");
            SmartServo claw = hw.servo("claw");
            boolean closed = false;

            display.show("Intake", intake::getPower);

            waitForStart();
            while (opModeIsActive()) {
                hw.invalidateCaches();
                driver.update();

                intake.setPower(driver.rightTrigger - driver.leftTrigger);
                if (driver.aPressed()) {
                    closed = !closed;
                    claw.setPosition(closed ? 0.7 : 0.2);
                }

                display.update();
            }
        }
    }
}
