package org.firstinspires.ftc.teamcode.examples;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import dev.cjomaa.hww.core.Hww;
import dev.cjomaa.hww.hardware.SmartMotor;
import dev.cjomaa.hww.hardware.SmartServo;

/**
 * Beginner-friendly TeleOp under Option B: standard FTC {@link LinearOpMode} that a brand-new
 * student can read top-to-bottom in 25 lines, while still getting manual bulk caching,
 * in-place {@code SmartGamepad} press detection, and {@code Display} telemetry.
 */
@Disabled
@TeleOp(name = "Example: Option B Beginner TeleOp")
public class OptionBBeginnerTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() {
        try (Hww hww = new Hww(this)) {
            SmartMotor intake = hww.hardware.motor("intake");
            SmartServo claw = hww.hardware.servo("claw");
            boolean clawClosed = false;

            hww.display.show("Intake Power", intake::getPower);

            waitForStart();
            while (opModeIsActive()) {
                hww.beginLoop();

                intake.setPower(hww.gamepad1.rightTrigger - hww.gamepad1.leftTrigger);
                if (hww.gamepad1.aPressed()) {
                    clawClosed = !clawClosed;
                    claw.setPosition(clawClosed ? 0.7 : 0.2);
                }

                hww.endLoop();
            }
        }
    }
}
