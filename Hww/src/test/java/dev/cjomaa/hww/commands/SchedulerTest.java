package dev.cjomaa.hww.commands;

import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

import static dev.cjomaa.hww.commands.Commands.*;
import static org.junit.Assert.*;

public class SchedulerTest {

    @Test
    public void conflictingCommandInterruptsPreviousByDefault() {
        Scheduler scheduler = new Scheduler();
        Object arm = new Object();
        AtomicBoolean firstInterrupted = new AtomicBoolean();
        AtomicBoolean secondStarted = new AtomicBoolean();

        Command first = Command.build()
                .doneWhen(() -> false)
                .onEnd(firstInterrupted::set)
                .requires(arm);
        Command second = Command.build()
                .onStart(() -> secondStarted.set(true))
                .doneWhen(() -> false)
                .requires(arm);

        scheduler.schedule(first);
        scheduler.update();
        assertTrue(scheduler.isRunning(first));

        scheduler.schedule(second);
        scheduler.update();
        assertTrue(firstInterrupted.get());
        assertFalse(scheduler.isRunning(first));
        assertTrue(secondStarted.get());
        assertTrue(scheduler.isRunning(second));
    }

    @Test
    public void uninterruptibleProtectsRunningCommandAndWaitQueuesNext() {
        Scheduler scheduler = new Scheduler();
        Object lift = new Object();
        AtomicBoolean done = new AtomicBoolean(false);
        AtomicBoolean skippedRan = new AtomicBoolean(false);
        AtomicBoolean waitedRan = new AtomicBoolean(false);

        Command guarded = Command.build()
                .doneWhen(done::get)
                .requires(lift)
                .uninterruptible();
        Command skipped = run(() -> skippedRan.set(true)).requires(lift).ifBusy(IfBusy.SKIP);
        Command waited = run(() -> waitedRan.set(true)).requires(lift).ifBusy(IfBusy.WAIT);

        scheduler.schedule(guarded);
        scheduler.update();

        scheduler.schedule(skipped);
        scheduler.schedule(waited);
        scheduler.update();
        assertTrue(scheduler.isRunning(guarded));
        assertFalse(skippedRan.get());
        assertFalse(waitedRan.get());
        assertTrue(scheduler.isScheduled(waited));

        done.set(true);
        scheduler.update(); // guarded ends
        scheduler.update(); // waited starts now that lift is free
        assertTrue(waitedRan.get());
    }

    @Test
    public void defaultCommandYieldsAndRestartsWhenRequirementFrees() {
        Scheduler scheduler = new Scheduler();
        Object drive = new Object();
        AtomicInteger defaultStarts = new AtomicInteger();
        AtomicBoolean overrideDone = new AtomicBoolean(false);

        Command defaultDrive = Command.build()
                .onStart(defaultStarts::incrementAndGet)
                .doneWhen(() -> false)
                .requires(drive);
        Command autoAlign = Command.build()
                .doneWhen(overrideDone::get)
                .requires(drive);

        scheduler.setDefault(defaultDrive);
        scheduler.updateDuringInit();
        assertEquals(0, defaultStarts.get()); // defaults stay off during INIT

        scheduler.update();
        assertEquals(1, defaultStarts.get());

        scheduler.schedule(autoAlign);
        scheduler.update();
        assertFalse(scheduler.isRunning(defaultDrive));
        assertTrue(scheduler.isRunning(autoAlign));

        overrideDone.set(true);
        scheduler.update(); // autoAlign completes
        scheduler.update(); // defaultDrive restarts
        assertEquals(2, defaultStarts.get());
    }

    @Test
    public void sequenceRunsStepsInOrderAndWaitSecondsUsesClock() {
        long[] fakeNanos = { 0L };
        LongSupplierBackup.withClock(() -> fakeNanos[0], () -> {
            Scheduler scheduler = new Scheduler();
            List<String> log = new ArrayList<>();

            Command routine = sequence(
                    () -> log.add("a"),
                    waitSeconds(0.5),
                    () -> log.add("b"));

            scheduler.schedule(routine);
            scheduler.update();
            assertEquals(Arrays.asList("a"), log);

            fakeNanos[0] = 300_000_000L; // 0.3 s
            scheduler.update();
            assertEquals(Arrays.asList("a"), log);

            fakeNanos[0] = 500_000_000L; // 0.5 s
            scheduler.update();
            assertEquals(Arrays.asList("a", "b"), log);
            assertFalse(scheduler.isRunning(routine));
        });
    }

    private static final class LongSupplierBackup {
        static void withClock(java.util.function.LongSupplier testClock, Runnable body) {
            java.util.function.LongSupplier previous = Commands.clock;
            Commands.clock = testClock;
            try {
                body.run();
            } finally {
                Commands.clock = previous;
            }
        }
    }
}
