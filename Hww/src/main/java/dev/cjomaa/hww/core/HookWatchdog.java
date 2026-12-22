package dev.cjomaa.hww.core;

import com.qualcomm.robotcore.util.RobotLog;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.Consumer;
import java.util.function.LongSupplier;

/**
 * Checks the active hook every 100 ms on a background thread. If the hook exceeds its time limit, the Driver
 * Station displays a warning. Each call to {@code tick()} resets the timer.
 */
final class HookWatchdog {
    private static final class Frame {
        final String hook;
        final long startedNanos;
        final long limitNanos;
        final AtomicBoolean warned = new AtomicBoolean();

        Frame(String hook, long startedNanos, long limitNanos) {
            this.hook = hook;
            this.startedNanos = startedNanos;
            this.limitNanos = limitNanos;
        }
    }

    private final Consumer<String> warn;
    private final LongSupplier clock;
    private final Deque<Frame> running = new ArrayDeque<>();   // touched only on the opmode thread
    private volatile Frame active;
    private volatile boolean stopped;
    private Thread thread;

    HookWatchdog() {
        this(RobotLog::addGlobalWarningMessage, System::nanoTime);
    }

    HookWatchdog(Consumer<String> warn, LongSupplier clock) {
        this.warn = warn;
        this.clock = clock;
    }

    void start() {
        stopped = false;
        thread = new Thread(() -> {
            while (!stopped) {
                check();
                try {
                    Thread.sleep(100);
                } catch (InterruptedException e) {
                    return;
                }
            }
        }, "HWW hook watchdog");
        thread.setDaemon(true);
        thread.start();
    }

    void stop() {
        stopped = true;
        if (thread != null) {
            thread.interrupt();
        }
    }

    void enter(String hook, long limitMs) {
        Frame frame = new Frame(hook, clock.getAsLong(), limitMs * 1_000_000L);
        running.push(frame);
        active = frame;
    }

    void exit() {
        running.pop();
        Frame outer = running.peek();
        if (outer == null) {
            active = null;
        } else {
            // The loop made progress, so the outer hook starts over with its own original limit.
            Frame resumed = new Frame(outer.hook, clock.getAsLong(), outer.limitNanos);
            running.pop();
            running.push(resumed);
            active = resumed;
        }
    }

    /** Called by the background thread. */
    void check() {
        Frame frame = active;
        if (frame == null || clock.getAsLong() - frame.startedNanos < frame.limitNanos) {
            return;
        }
        if (!frame.warned.compareAndSet(false, true)) {
            return;
        }
        warn.accept(frame.hook + " has been running for over " + (frame.limitNanos / 1_000_000_000L)
                + " s, so the loop has stopped. Hooks must return quickly: to wait for something, "
                + "schedule a command (waitUntil, lift.moveTo, ...) instead of looping.");
    }
}
