package dev.cjomaa.hww.core;

import android.os.SystemClock;
import dev.cjomaa.hww.commands.Command;
import dev.cjomaa.hww.utilities.Pose;

import java.util.Locale;
import java.util.Objects;

/**
 * Autonomous opmode with a shared {@link Robot} definition. At INIT, HWW constructs {@link #robot} and
 * applies {@link #startPose()} before {@link #onInitialize()}. At START, HWW calls {@link #onRun()}, then
 * builds and schedules {@link #routine()}. The routine can use selections made in {@link #onInitLoop()}.
 * Telemetry reports its elapsed time.
 * <pre>{@code
 * public abstract class FarAuto extends RobotAuto<MyRobot> {
 *     static final Pose START = new Pose(-63, 12, 0), SCORING = new Pose(-24, 24, 45);   // red's
 *
 *     @Override protected Pose startPose() { return robot.fromRed(START); }
 *     @Override protected Command routine() {
 *         return sequence(robot.drive.fromRed().lineTo(SCORING), robot.shooter.fireAll());
 *     }
 *
 *     @Autonomous(name = "Red Far")  public static class Red extends FarAuto implements RedAlliance {}
 *     @Autonomous(name = "Blue Far") public static class Blue extends FarAuto implements BlueAlliance {}
 * }
 * }</pre>
 * The example shares one routine between two alliance-specific opmodes. {@code fromRed} maps poses using
 * {@link Robot#fieldSymmetry()}. {@link PedroRobot} provides {@code robot.drive}. The SDK requires
 * registered opmode classes to be top-level or static.
 */
public abstract class RobotAuto<R extends Robot> extends OpModeCore {
    /** The robot, built before {@link #onInitialize()}. */
    protected R robot;

    /** Not available in autos: competition rules don't allow gamepad input during auto, init included. */
    @Deprecated
    protected final NoGamepadsInAuto gamepad1 = null;

    /** Not available in autos: competition rules don't allow gamepad input during auto, init included. */
    @Deprecated
    protected final NoGamepadsInAuto gamepad2 = null;

    /** Placeholder for the SDK's gamepads in autos, so using them fails to compile with this name. */
    public static final class NoGamepadsInAuto {
        private NoGamepadsInAuto() {
        }
    }

    private Alliance alliance;
    private Command routine;
    private MatchStateConfig<R> stateConfig;
    private MatchStateConfig.Snapshot latest, sampling;
    private boolean routineCompleted;
    private long startNanos;
    private double endedAfterSeconds = Double.NaN;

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
     * @return the initial field pose for {@link #getAlliance()}, or {@code null} to retain the robot's
     * initial estimate
     */
    protected abstract Pose startPose();

    /** @return the command HWW schedules after {@link #onRun()} for the first active loop */
    protected abstract Command routine();

    /**
     * Return a shared configuration such as {@code MyRobot.MATCH} to pass measurements to the next
     * teleop. Called once at INIT. The default is null, which disables sampling.
     */
    protected MatchStateConfig<R> matchStateConfig() {
        return null;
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
        Pose start = startPose();
        if (start != null) {
            robot.setPose(start);
        }
        display.show("Alliance", this::getAlliance);
        display.show("Auto", this::status);
        stateConfig = matchStateConfig();
        if (stateConfig != null) {
            latest = new MatchStateConfig.Snapshot(stateConfig, getClass(), robot);
            sampling = new MatchStateConfig.Snapshot(stateConfig, getClass(), robot);
        }
    }

    @Override
    final void robotStart() {
        routine = Objects.requireNonNull(routine(), getClass().getSimpleName() + ".routine() returned null");
        startNanos = SystemClock.elapsedRealtimeNanos();
        schedule(routine);
    }

    @Override
    final void robotTick(boolean started) {
        robot.frameworkUpdate(started);
        if (routine != null && Double.isNaN(endedAfterSeconds) && !isScheduled(routine)) {
            endedAfterSeconds = (SystemClock.elapsedRealtimeNanos() - startNanos) / 1e9;
        }
    }

    @Override
    final void commandFinished(Command command) {
        if (command == routine) {
            routineCompleted = true;
        }
    }

    @Override
    final void robotAfterTick() {
        // A hook can call tick() before START. STOP may also interrupt a loop partway through.
        if (stateConfig != null && routine != null && !isStopRequested()) {
            watched("handoff", HOOK_LIMIT_MS, this::sampleHandoff);
        }
    }

    private void sampleHandoff() {
        long now = SystemClock.elapsedRealtimeNanos();
        sampling.autoRunSeconds = (now - startNanos) / 1e9;
        sampling.routineCompleted = routineCompleted;
        stateConfig.sample(robot, sampling, now);
        // If STOP arrived inside a getter, keep the preceding completed loop intact.
        if (isStopRequested()) return;
        MatchStateConfig.Snapshot previous = latest;
        latest = sampling;
        sampling = previous;
        if (latest.problem != null && !latest.problem.equals(previous.problem)) {
            display.log.debug("Handoff sample skipped. " + latest.problem);
        }
    }

    @Override
    final void robotFinished() {
        if (latest != null) {
            HandoffDelivery.send(this, latest);
        }
    }

    private String status() {
        if (routine == null) {
            return "waiting for start";
        }
        if (!Double.isNaN(endedAfterSeconds)) {
            return String.format(Locale.US, "routine ended after %.1f s", endedAfterSeconds);
        }
        return String.format(Locale.US, "running, %.1f s", (SystemClock.elapsedRealtimeNanos() - startNanos) / 1e9);
    }
}
