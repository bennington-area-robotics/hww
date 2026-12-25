package dev.cjomaa.hww.core;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Base class for teleops. {@link #gamepad1} and {@link #gamepad2} contain snapshots of the current and
 * previous gamepad readings. A press or release has the same value throughout {@link #onInitLoop()} or
 * {@link #onTick()} and the commands that follow.
 * <pre>{@code
 * @Override protected void onTick() {
 *     intake.setPower(gamepad1.rightTrigger);
 *     if (gamepad2.aPressed()) schedule(robot.lift.moveTo(28));
 * }
 * }</pre>
 * A button held through START does not register a second press. HWW replaces both snapshots each loop. A
 * command can read the latest input through a supplier such as {@code () -> gamepad1.leftStickX}. Saving
 * {@code gamepad1} would retain a single loop's readings. {@link SmartGamepad#getRaw()} returns the live SDK
 * gamepad.
 */
public abstract class TeleOpCore extends OpModeCore {

    /** Driver 1's gamepad, refreshed in place every loop: buttons, sticks, presses ({@code aPressed()}), rumble. */
    protected SmartGamepad gamepad1;

    /** Driver 2's gamepad, refreshed in place every loop. */
    protected SmartGamepad gamepad2;

    @Override
    final void frameworkInitialize() {
        // Nothing counts as pressed at INIT: SmartGamepad starts from the current state.
        gamepad1 = new SmartGamepad(sdkGamepad1());
        gamepad2 = new SmartGamepad(sdkGamepad2());
    }

    @Override
    final void frameworkInitTick() {
        gamepad1.update();
        gamepad2.update();
    }

    @Override
    final void frameworkTick() {
        gamepad1.update();
        gamepad2.update();
        super.frameworkTick();
    }
}
