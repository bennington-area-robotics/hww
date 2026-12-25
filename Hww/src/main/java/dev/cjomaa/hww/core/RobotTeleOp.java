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
    private boolean restored;

    /**
     * By default, HWW determines the alliance at INIT from {@link RedAlliance} or {@link BlueAlliance}.
     * Override this method to select the alliance another way.
     * @throws IllegalStateException if the default implementation finds both markers or neither
     */
    protected Alliance alliance() {
        return Alliance.ofOpMode(this);
    }

    /**
     * Constructs this opmode's robot at INIT, e.g. {@code return new MyRobot(context);}.
     * Using a regular constructor call gives compile-time checking and IDE navigation instead of
     * reflection.
     */
    protected abstract R createRobot(RobotContext context);

    /**
     * @return the initial field pose if none was restored, or {@code null} (the default) to retain the
     * robot's initial estimate
     */
    protected Pose startPose() {
        return null;
    }

    /**
     * Return the same {@link MatchStateConfig} as the auto to restore its values before
     * {@link #onInitialize()}. Called once at INIT. Null (the default) starts fresh.
     */
    protected MatchStateConfig<R> matchStateConfig() {
        return null;
    }

    /** Whether this run restored the previous auto's snapshot. Available in onInitialize(). */
    protected final boolean restoredFromAuto() {
        return restored;
    }

    /** @return the alliance this run plays for. */
    protected final Alliance getAlliance() {
        return alliance;
    }

    @Override
    final void robotInitialize() {
        alliance = Objects.requireNonNull(alliance(), getClass().getSimpleName() + ".alliance() returned null");
        RobotContext context = new RobotContext(hardware, hardware.getHardwareMap(), display, alliance);
        robot = Objects.requireNonNull(createRobot(context),
                getClass().getSimpleName() + ".createRobot(context) returned null");
        HandoffDelivery.Offer offer = incomingHandoff;
        incomingHandoff = null;
        MatchStateConfig<R> stateConfig = matchStateConfig();
        display.show("Alliance", this::getAlliance);
        boolean restore = offer != null && offer.decide(this, robot, stateConfig);
        if (!restore || !stateConfig.includesPose()) {
            Pose start = startPose();
            if (start != null) {
                robot.setPose(start);
            }
        }
        if (restore) {
            stateConfig.restore(robot, offer.snapshot);
            restored = true;
            offer.reportRestored(this);
        } else if (offer == null && stateConfig != null) {
            HandoffDelivery.Offer.report(this, "skipped, no handoff from the previous opmode");
        }
    }

    @Override
    final void robotTick(boolean started) {
        robot.frameworkUpdate(started);
    }
}
