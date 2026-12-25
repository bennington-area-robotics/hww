package dev.cjomaa.hww.core;

import dev.cjomaa.hww.utilities.Pose;

import java.util.Objects;

/**
 * Teleop with a shared {@link Robot} definition. At INIT, HWW constructs {@link #robot} and restores
 * eligible measurements from {@link #matchStateConfig()} before {@link #onInitialize()}. A restored pose
 * takes precedence over {@link #startPose()}.
 * <pre>{@code
 * public abstract class MainTeleOp extends RobotTeleOp<MyRobot> {
 *     @Override protected void onInitialize() {
 *         setDefault(robot.drive.fieldCentric(() -> -gamepad1.leftStickY, () -> -gamepad1.leftStickX, () -> -gamepad1.rightStickX));
 *     }
 *     @Override protected void onInitLoop() {
 *         // Face away from the driver, then press Options.
 *         if (gamepad1.optionPressed()) robot.drive.resetHeading();
 *     }
 *     @Override protected void onTick() { if (gamepad2.aPressed()) schedule(robot.lift.moveTo(28)); }
 *
 *     @TeleOp(name = "Red TeleOp")  public static class Red extends MainTeleOp implements RedAlliance {}
 *     @TeleOp(name = "Blue TeleOp") public static class Blue extends MainTeleOp implements BlueAlliance {}
 * }
 * }</pre>
 * The example registers one opmode per alliance and shares the teleop logic between them.
 */
public abstract class RobotTeleOp<R extends Robot> extends TeleOpCore {
    /** The robot, built before {@link #onInitialize()}. */
    protected R robot;
    private Alliance alliance;

    /**
     * By default, HWW determines the alliance at INIT from {@link RedAlliance} or {@link BlueAlliance}.
     * Override this method to select the alliance another way.
     * @throws IllegalStateException if the default implementation finds both markers or neither
     */
    protected Alliance alliance() {
        return Alliance.ofOpMode(this);
    }

    /**
     * @return the initial field pose, or {@code null} (the default) to retain the robot's initial estimate
     */
    protected Pose startPose() {
        return null;
    }

    /** @return the alliance this run plays for. */
    protected final Alliance getAlliance() {
        return alliance;
    }

    @Override
    final void robotInitialize() {
        alliance = Objects.requireNonNull(alliance(), getClass().getSimpleName() + ".alliance() returned null");
        robot = Robots.create(getClass(), RobotTeleOp.class,
                new RobotContext(hardware, hardware.getHardwareMap(), display, alliance));
        display.show("Alliance", this::getAlliance);
        Pose start = startPose();
        if (start != null) {
            robot.setPose(start);
        }
    }

    @Override
    final void robotTick(boolean started) {
        robot.frameworkUpdate(started);
    }
}
