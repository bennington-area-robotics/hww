package dev.cjomaa.hww.core;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import dev.cjomaa.hww.hardware.Hardware;
import dev.cjomaa.hww.commands.Action;
import dev.cjomaa.hww.commands.Command;
import dev.cjomaa.hww.commands.Scheduler;
import dev.cjomaa.hww.utilities.PersistentStorage;

/**
 * Base class for HWW opmodes. Override any of these hooks without calling {@code super}.
 * <ul>
 * <li>{@link #onInitialize()} runs once at INIT after hardware and telemetry are available.</li>
 * <li>{@link #onInitLoop()} runs each loop before START. Scheduled commands and mechanism controls run
 * immediately afterward.</li>
 * <li>{@link #onRun()} runs once at START.</li>
 * <li>{@link #beforeTick()} and {@link #onTick()} run each active loop, before and after the framework
 * refreshes device readings.</li>
 * </ul>
 * A blocking hook prevents the next loop from running. Schedule commands such as {@code lift.moveTo(28)} or
 * {@code waitUntil(...)} to wait while controls continue updating. The Driver Station displays a warning
 * after one second in a hook or ten seconds in {@code onInitialize}.
 * <p>
 * To share a robot definition between opmodes, extend {@link RobotTeleOp} or {@link RobotAuto}.
 */
public abstract class OpModeCore extends LinearOpMode {
    static final long HOOK_LIMIT_MS = 1_000;
    static final long INIT_LIMIT_MS = 10_000;

    private static OpModeCore instance;
    protected Hardware hardware;
    /** Telemetry and logging for this opmode. See {@link Display}. */
    protected Display display;

    /**
     * Hides SDK telemetry. {@link #display} manages Driver Station output through {@code show}, {@code put},
     * and {@code log}.
     */
    @Deprecated
    protected final UseDisplayInstead telemetry = null;

    /**
     * Hides the SDK hardware map. {@link #hardware} caches device wrappers. Libraries can access the SDK map
     * through {@code hardware.getHardwareMap()}.
     */
    @Deprecated
    protected final UseHardwareInstead hardwareMap = null;

    /**
     * Hides the SDK gamepad. {@link TeleOpCore} and {@link RobotTeleOp} expose both controllers as
     * {@link SmartGamepad} instances.
     */
    @Deprecated
    protected final UseTeleOpCoreForGamepads gamepad1 = null;

    /** See {@link #gamepad1}. */
    @Deprecated
    protected final UseTeleOpCoreForGamepads gamepad2 = null;

    /** Prevents direct use of SDK gamepad fields outside teleop. */
    public static final class UseTeleOpCoreForGamepads {
        private UseTeleOpCoreForGamepads() {
        }
    }

    /** Prevents direct writes to SDK telemetry. See {@link #display}. */
    public static final class UseDisplayInstead {
        private UseDisplayInstead() {
        }
    }

    /** Prevents direct use of the SDK hardware map. See {@link #hardware}. */
    public static final class UseHardwareInstead {
        private UseHardwareInstead() {
        }
    }

    private final Scheduler scheduler = new Scheduler(this::commandFinished);
    private final HookWatchdog watchdog = new HookWatchdog();
    HandoffDelivery.Offer incomingHandoff;

    /**
     * @return the last HWW opmode to enter {@link #runOpMode()}, or {@code null} before the first run. The
     * reference remains available after STOP.
     */
    public static OpModeCore getInstance() {
        return instance;
    }

    /**
     * Runs initialization, the init loop, and the active loop. Cleanup also runs on STOP during INIT or if a
     * hook throws.
     */
    @Override
    public final void runOpMode() {
        instance = this;
        watchdog.start();
        try {
            initialize();
            while (opModeInInit()) {
                initTick();
            }
            if (isStopRequested()) {
                return;
            }
            watched("onRun", HOOK_LIMIT_MS, this::onRun);
            robotStart();
            while (opModeIsActive()) {
                tick();
            }
        } finally {
            try {
                if (hardware != null) {
                    robotStop();
                }
            } finally {
                if (hardware != null) {
                    hardware.close();
                }
                Display.clearCurrent(display);
                watchdog.stop();
            }
        }
        // Reached only after START and normal cleanup, never after an exception or STOP in INIT.
        robotFinished();
    }

    private void initialize() {
        this.hardware = new Hardware(super.hardwareMap);
        PersistentStorage.init(super.hardwareMap);
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        this.display = new Display(super.telemetry, new Display.Panels() {
            @Override
            public void addData(String key, Object value) {
                panels.addData(key, value);
            }

            @Override
            public void addLine(String line) {
                panels.addLine(line);
            }

            @Override
            public void update() {
                panels.update();
            }
        }, Display::writeToRobotLog);
        Display.setCurrent(display);
        frameworkInitialize();
        robotInitialize();
        // RobotTeleOp already considered its offer while choosing the start pose.
        if (incomingHandoff != null) {
            incomingHandoff.decide(this, null, null);
            incomingHandoff = null;
        }
        watched("onInitialize", INIT_LIMIT_MS, this::onInitialize);
    }

    private void initTick() {
        hardware.invalidateCaches();
        frameworkInitTick();
        robotTick(false);
        watched("onInitLoop", HOOK_LIMIT_MS, this::onInitLoop);
        watched("a command", HOOK_LIMIT_MS, scheduler::updateDuringInit);
        hardware.updateControls();
        display.update();
    }

    /**
     * Runs one active loop. After {@link #beforeTick()}, HWW refreshes device caches and teleop
     * gamepads, updates the robot, calls {@link #onTick()}, steps the scheduler, updates mechanism
     * controls, samples match state, and finally flushes telemetry so the Driver Station reflects
     * this loop's decisions (matching {@code initTick()}).
     */
    public final void tick() {
        watched("beforeTick", HOOK_LIMIT_MS, this::beforeTick);
        frameworkTick();
        robotTick(true);
        watched("onTick", HOOK_LIMIT_MS, this::onTick);
        watched("a command", HOOK_LIMIT_MS, scheduler::update);
        hardware.updateControls();
        robotAfterTick();
        display.update();
    }

    /**
     * Adds an "HWW Diagnostics" section to {@link #display} showing active/waiting commands and
     * every registered mechanism control's current state (position, target, power, manual/disabled).
     * Call once in {@link #onInitialize()} when debugging why a mechanism isn't moving.
     */
    protected final void showDiagnostics() {
        Display.Section diagnostics = display.section("HWW Diagnostics");
        diagnostics.show("Commands", scheduler::diagnosticSummary);
        diagnostics.show("Controls", hardware::diagnosticSummary);
    }

    /**
     * HWW manages the transition from INIT to START. {@link #onRun()} runs once at START.
     * @throws IllegalStateException on every call
     */
    @Deprecated
    @Override
    public final void waitForStart() {
        throw new IllegalStateException(
                "waitForStart() isn't used in HWW opmodes: the framework runs init and start itself. Put code for start in onRun().");
    }

    // ---------------------------------------------------------------------------------------------
    // Hooks for your code. None need super.
    // ---------------------------------------------------------------------------------------------

    /** Once, when INIT is pressed, after {@link #hardware} and telemetry are ready. */
    protected void onInitialize() {
    }

    /** Runs each init loop with fresh readings. The scheduler processes commands queued here in the same loop. */
    protected void onInitLoop() {
    }

    /** Once, when start is pressed. */
    protected void onRun() {
    }

    /** Every loop after start, before fresh readings are taken. */
    protected void beforeTick() {
    }

    /** Runs after the robot update and before scheduled commands in each active loop. */
    protected void onTick() {
    }

    // ---------------------------------------------------------------------------------------------
    // Framework steps. Package-private, so only the framework's own classes can hook in.
    // ---------------------------------------------------------------------------------------------

    /** The SDK's gamepads, for the framework's own classes. */
    com.qualcomm.robotcore.hardware.Gamepad sdkGamepad1() {
        return super.gamepad1;
    }

    com.qualcomm.robotcore.hardware.Gamepad sdkGamepad2() {
        return super.gamepad2;
    }

    /** Framework setup before {@link #onInitialize()}. */
    void frameworkInitialize() {
    }

    /** Framework work each init loop, before {@link #onInitLoop()}. */
    void frameworkInitTick() {
    }

    /** Fresh readings each loop after start. */
    void frameworkTick() {
        hardware.invalidateCaches();
    }

    /** Building the robot, before {@link #onInitialize()}. */
    void robotInitialize() {
    }

    /** Right after {@link #onRun()}. */
    void robotStart() {
    }

    /** Updates framework-owned robot hardware each loop and runs the user robot update after START. */
    void robotTick(boolean started) {
    }

    /** After commands and controls, while this loop's readings are still available. */
    void robotAfterTick() {
    }

    /** A scheduled command ended normally. */
    void commandFinished(Command command) {
    }

    /** After a started opmode ends normally. Hardware has already closed. */
    void robotFinished() {
    }

    /** When the opmode ends, however it ends, before hardware is closed. */
    void robotStop() {
        scheduler.cancelAll();
    }

    /** Runs {@code code}, warning on the Driver Station if it hasn't returned after {@code limitMs}. */
    final void watched(String hook, long limitMs, Runnable code) {
        watchdog.enter(hook, limitMs);
        try {
            code.run();
        } finally {
            watchdog.exit();
        }
    }

    // ---------------------------------------------------------------------------------------------
    // Commands. The scheduler belongs to this opmode run, so nothing carries over to the next one.
    // Explicitly scheduled commands run during INIT too. Defaults begin at START.
    // ---------------------------------------------------------------------------------------------

    /**
     * Queues {@code action}, a command or plain code, for the next scheduler update. Actions queued in
     * {@link #onTick()} or {@link #onInitLoop()} are processed in the same loop. See
     * {@link Scheduler#schedule}.
     */
    protected final void schedule(Action action) {
        scheduler.schedule(action);
    }

    /** Interrupts a running command or removes it from the queue. */
    protected final void cancel(Command command) {
        scheduler.cancel(command);
    }

    /** Cancels running and queued commands. Registered defaults can restart when their requirements are free. */
    protected final void cancelAll() {
        scheduler.cancelAll();
    }

    /** @return whether {@code command} is running or waiting to run. */
    protected final boolean isScheduled(Command command) {
        return scheduler.isScheduled(command);
    }

    /**
     * Registers {@code command} to run after START whenever its requirements are free. See
     * {@link Scheduler#setDefault}.
     */
    protected final void setDefault(Command command) {
        scheduler.setDefault(command);
    }

    /** Removes a registered default and interrupts it if running. */
    protected final void removeDefault(Command command) {
        scheduler.removeDefault(command);
    }

    /** @return this opmode's scheduler, for code outside the opmode that schedules commands. */
    public final Scheduler getScheduler() {
        return scheduler;
    }
}
