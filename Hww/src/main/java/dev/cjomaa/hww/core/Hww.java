package dev.cjomaa.hww.core;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import dev.cjomaa.hww.commands.Action;
import dev.cjomaa.hww.commands.Command;
import dev.cjomaa.hww.commands.Scheduler;
import dev.cjomaa.hww.hardware.Hardware;
import dev.cjomaa.hww.utilities.PersistentStorage;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/**
 * Composable HWW runtime for a standard FTC {@link LinearOpMode}.
 * <p>
 * Instead of extending a multi-layer opmode hierarchy ({@code OpModeCore -> TeleOpCore -> RobotTeleOp}),
 * construct one {@code Hww} inside {@code runOpMode()} with try-with-resources. Every step of the
 * loop is visible right in the opmode file, in order:
 * <pre>{@code
 * @TeleOp(name = "Red Drive")
 * public class RedDrive extends LinearOpMode {
 *     @Override
 *     public void runOpMode() {
 *         try (Hww hww = new Hww(this)) {
 *             MyRobot robot = new MyRobot(hww, Alliance.RED);
 *             hww.setDefault(robot.drive.fieldCentric(
 *                     () -> -hww.gamepad1.leftStickY,
 *                     () -> -hww.gamepad1.leftStickX,
 *                     () -> -hww.gamepad1.rightStickX));
 *
 *             while (opModeInInit()) {
 *                 hww.beginLoop();
 *                 if (hww.gamepad1.optionPressed()) robot.drive.resetHeading();
 *                 hww.endInitLoop();
 *             }
 *             if (isStopRequested()) return;
 *
 *             while (opModeIsActive()) {
 *                 hww.beginLoop();
 *                 if (hww.gamepad2.yPressed()) hww.schedule(robot.score());
 *                 hww.endLoop();
 *             }
 *         }
 *     }
 * }
 * }</pre>
 */
public final class Hww implements AutoCloseable {
    /** Cached device wrappers and manual bulk caching for this opmode run. */
    public final Hardware hardware;

    /** Driver Station + Panels telemetry and hub logging. */
    public final Display display;

    /** Command scheduler for this opmode run. */
    public final Scheduler scheduler = new Scheduler();

    /** Driver 1's gamepad, refreshed in place on every {@link #beginLoop()}. */
    public final SmartGamepad gamepad1;

    /** Driver 2's gamepad, refreshed in place on every {@link #beginLoop()}. */
    public final SmartGamepad gamepad2;

    private final List<Runnable> loopUpdaters = new ArrayList<>();
    private boolean closed;

    /** Sets up bulk caching, Panels + Driver Station display, storage, and gamepads for {@code opMode}. */
    public Hww(LinearOpMode opMode) {
        Objects.requireNonNull(opMode, "opMode");
        this.hardware = new Hardware(opMode.hardwareMap);
        PersistentStorage.init(opMode.hardwareMap);
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        this.display = new Display(opMode.telemetry, new Display.Panels() {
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
        this.gamepad1 = new SmartGamepad(opMode.gamepad1);
        this.gamepad2 = new SmartGamepad(opMode.gamepad2);
    }

    /**
     * Registers a per-loop updater (such as Pedro's {@code follower::update}) to run automatically
     * during {@link #beginLoop()} right after bulk caches are cleared.
     */
    public void onLoop(Runnable updater) {
        loopUpdaters.add(Objects.requireNonNull(updater, "updater"));
    }

    /**
     * Start of every INIT or active loop: clears hub bulk caches, invalidates device caches,
     * refreshes both gamepads in place, and runs registered loop updaters (such as localization).
     */
    public void beginLoop() {
        hardware.invalidateCaches();
        gamepad1.update();
        gamepad2.update();
        for (Runnable updater : loopUpdaters) {
            updater.run();
        }
    }

    /**
     * End of an INIT loop: steps explicitly scheduled commands (without starting default commands),
     * updates mechanism controls, and flushes telemetry.
     */
    public void endInitLoop() {
        scheduler.updateDuringInit();
        hardware.updateControls();
        display.update();
    }

    /**
     * End of an active loop: steps scheduled and default commands, updates mechanism controls,
     * and flushes telemetry.
     */
    public void endLoop() {
        scheduler.update();
        hardware.updateControls();
        display.update();
    }

    // ---------------------------------------------------------------------------------------------
    // Scheduler convenience delegates
    // ---------------------------------------------------------------------------------------------

    public void schedule(Action action) {
        scheduler.schedule(action);
    }

    public void cancel(Command command) {
        scheduler.cancel(command);
    }

    public void cancelAll() {
        scheduler.cancelAll();
    }

    public boolean isScheduled(Command command) {
        return scheduler.isScheduled(command);
    }

    public void setDefault(Command command) {
        scheduler.setDefault(command);
    }

    public void removeDefault(Command command) {
        scheduler.removeDefault(command);
    }

    /** Cancels all commands, closes hardware resources, and detaches the display. Safe to call twice. */
    @Override
    public void close() {
        if (closed) {
            return;
        }
        closed = true;
        try {
            scheduler.cancelAll();
        } finally {
            hardware.close();
            Display.clearCurrent(display);
        }
    }
}
