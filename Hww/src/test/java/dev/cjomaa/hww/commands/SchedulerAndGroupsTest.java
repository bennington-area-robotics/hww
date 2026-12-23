package dev.cjomaa.hww.commands;

import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

import static dev.cjomaa.hww.commands.Commands.*;
import static org.junit.jupiter.api.Assertions.*;

class SchedulerAndGroupsTest {
    @Test
    void sequenceCancelAllInStartDoesNotRunSubsequentStepsOrDoubleEnd() {
        Scheduler scheduler = new Scheduler();
        List<String> events = new ArrayList<>();
        Command seq = sequence(
                Command.build()
                        .onStart(() -> events.add("step0:start"))
                        .doneWhen(() -> true)
                        .onEnd(interrupted -> events.add("step0:end:" + interrupted)),
                Command.build()
                        .onStart(() -> {
                            events.add("step1:start");
                            scheduler.cancelAll();
                        })
                        .onUpdate(() -> events.add("step1:update"))
                        .doneWhen(() -> true)
                        .onEnd(interrupted -> events.add("step1:end:" + interrupted)),
                Command.build()
                        .onStart(() -> events.add("step2:start"))
                        .doneWhen(() -> true));

        scheduler.schedule(seq);
        scheduler.update();

        assertEquals(Arrays.asList("step0:start", "step0:end:false", "step1:start", "step1:end:true"), events);
        assertFalse(scheduler.isRunning(seq));
    }

    @Test
    void sequenceCancelInEndDoesNotDoubleEndOrAdvance() {
        Scheduler scheduler = new Scheduler();
        List<String> events = new ArrayList<>();
        Command seq = sequence(
                Command.build()
                        .onStart(() -> events.add("a:start"))
                        .doneWhen(() -> true)
                        .onEnd(interrupted -> {
                            events.add("a:end:" + interrupted);
                            scheduler.cancelAll();
                        }),
                Command.build()
                        .onStart(() -> events.add("b:start"))
                        .doneWhen(() -> true));

        scheduler.schedule(seq);
        scheduler.update();

        assertEquals(Arrays.asList("a:start", "a:end:false"), events);
    }

    @Test
    void repeatCancelInUpdateDoesNotDoubleEnd() {
        Scheduler scheduler = new Scheduler();
        AtomicInteger ends = new AtomicInteger();
        Command rep = repeat(Command.build()
                .onUpdate(scheduler::cancelAll)
                .doneWhen(() -> true)
                .onEnd(i -> ends.incrementAndGet()));

        scheduler.schedule(rep);
        scheduler.update();

        assertEquals(1, ends.get());
        assertFalse(scheduler.isRunning(rep));
    }

    @Test
    void deferredStartExceptionIsNotMaskedByCancelAll() {
        Scheduler scheduler = new Scheduler();
        Command bad = defer(() -> {
            throw new IllegalStateException("boom");
        });
        scheduler.schedule(bad);

        IllegalStateException thrown = assertThrows(IllegalStateException.class, scheduler::update);
        assertEquals("boom", thrown.getMessage());
        assertDoesNotThrow(scheduler::cancelAll);
        assertFalse(scheduler.isRunning(bad));
    }

    @Test
    void deferredHonorsCancelAllDuringFactoryExecution() {
        Scheduler scheduler = new Scheduler();
        AtomicBoolean childStarted = new AtomicBoolean();
        Command deferred = defer(() -> {
            scheduler.cancelAll();
            return run(() -> childStarted.set(true));
        });

        scheduler.schedule(deferred);
        scheduler.update();

        assertFalse(childStarted.get());
        assertFalse(scheduler.isRunning(deferred));
    }

    @Test
    void parallelStartExceptionEndsOnlyStartedChildrenAndPreservesOriginalException() {
        Scheduler scheduler = new Scheduler();
        List<String> events = new ArrayList<>();
        Command p = parallel(
                Command.build()
                        .onStart(() -> events.add("c0:start"))
                        .onEnd(i -> events.add("c0:end:" + i)),
                Command.build()
                        .onStart(() -> {
                            events.add("c1:start");
                            throw new IllegalStateException("c1 boom");
                        })
                        .onEnd(i -> events.add("c1:end:" + i)),
                Command.build()
                        .onStart(() -> events.add("c2:start"))
                        .onEnd(i -> events.add("c2:end:" + i)));

        scheduler.schedule(p);
        IllegalStateException thrown = assertThrows(IllegalStateException.class, scheduler::update);
        assertEquals("c1 boom", thrown.getMessage());
        assertEquals(Arrays.asList("c0:start", "c1:start", "c0:end:true", "c1:end:true"), events);
        assertDoesNotThrow(scheduler::cancelAll);
    }

    @Test
    void leafCommandStartExceptionRunsEndTrueOnceAndPreservesOriginalException() {
        Scheduler scheduler = new Scheduler();
        AtomicInteger ends = new AtomicInteger();
        Command bad = Command.build()
                .onStart(() -> {
                    throw new IllegalStateException("start failed");
                })
                .onEnd(interrupted -> {
                    assertTrue(interrupted);
                    ends.incrementAndGet();
                    throw new RuntimeException("cleanup failed");
                });

        scheduler.schedule(bad);
        IllegalStateException thrown = assertThrows(IllegalStateException.class, scheduler::update);
        assertEquals("start failed", thrown.getMessage());
        assertEquals(1, thrown.getSuppressed().length);
        assertEquals("cleanup failed", thrown.getSuppressed()[0].getMessage());
        assertEquals(1, ends.get());
        assertFalse(scheduler.isRunning(bad));
        assertDoesNotThrow(scheduler::cancelAll);
        assertEquals(1, ends.get());
    }

    @Test
    void cancelAllIsolatesExceptionsAndStopsAllCommands() {
        Scheduler scheduler = new Scheduler();
        AtomicBoolean secondEnded = new AtomicBoolean();
        Command c1 = Command.build().onEnd(i -> {
            throw new IllegalStateException("end1");
        });
        Command c2 = Command.build().onEnd(i -> secondEnded.set(true));

        scheduler.schedule(c1);
        scheduler.schedule(c2);
        scheduler.update();

        IllegalStateException thrown = assertThrows(IllegalStateException.class, scheduler::cancelAll);
        assertEquals("end1", thrown.getMessage());
        assertTrue(secondEnded.get());
        assertFalse(scheduler.isRunning(c1));
        assertFalse(scheduler.isRunning(c2));
    }

    @Test
    void requirementFreeWaitCommandDoesNotStartDuplicateConcurrentRun() {
        Scheduler scheduler = new Scheduler();
        AtomicInteger starts = new AtomicInteger();
        AtomicInteger updates = new AtomicInteger();
        AtomicBoolean finish = new AtomicBoolean();
        Command cmd = Command.build()
                .onStart(starts::incrementAndGet)
                .onUpdate(updates::incrementAndGet)
                .doneWhen(finish::get)
                .ifBusy(IfBusy.WAIT);

        scheduler.schedule(cmd);
        scheduler.update();
        assertEquals(1, starts.get());
        assertEquals(1, updates.get());

        scheduler.schedule(cmd);
        scheduler.update();
        assertEquals(1, starts.get());
        assertEquals(2, updates.get());

        finish.set(true);
        scheduler.update();
        assertEquals(1, starts.get());
        assertEquals(3, updates.get());

        finish.set(false);
        scheduler.update();
        assertEquals(2, starts.get());
    }

    @Test
    void raceEvaluatesIsDoneOncePerChildOnWinningTick() {
        Scheduler scheduler = new Scheduler();
        AtomicInteger winnerDoneChecks = new AtomicInteger();
        List<String> ends = new ArrayList<>();
        Command winner = Command.build()
                .doneWhen(() -> winnerDoneChecks.incrementAndGet() == 1)
                .onEnd(interrupted -> ends.add("winner:" + interrupted));
        Command loser = Command.build()
                .doneWhen(() -> false)
                .onEnd(interrupted -> ends.add("loser:" + interrupted));

        scheduler.schedule(race(winner, loser));
        scheduler.update();

        assertEquals(1, winnerDoneChecks.get());
        assertEquals(Arrays.asList("winner:false", "loser:true"), ends);
    }

    @Test
    void setDefaultSameCommandIsIdempotentAndDoesNotRestart() {
        Scheduler scheduler = new Scheduler();
        Object mech = new Object();
        AtomicInteger starts = new AtomicInteger();
        AtomicInteger ends = new AtomicInteger();
        Command def = Command.build()
                .onStart(starts::incrementAndGet)
                .onEnd(i -> ends.incrementAndGet())
                .requires(mech);

        scheduler.setDefault(def);
        scheduler.update();
        scheduler.setDefault(def);
        scheduler.update();

        assertEquals(1, starts.get());
        assertEquals(0, ends.get());
    }

    @Test
    void defaultStartModifyingDefaultsDoesNotThrowConcurrentModification() {
        Scheduler scheduler = new Scheduler();
        Object mech1 = new Object();
        Object mech2 = new Object();
        Command def2 = Command.build().requires(mech2);
        Command def1 = Command.build()
                .onStart(() -> scheduler.setDefault(def2))
                .requires(mech1);

        scheduler.setDefault(def1);
        assertDoesNotThrow(scheduler::update);
    }

    @Test
    void cancelDuringPendingBatchPreventsLaterCommandFromStarting() {
        Scheduler scheduler = new Scheduler();
        AtomicBoolean secondStarted = new AtomicBoolean();
        Command c2 = Command.build().onStart(() -> secondStarted.set(true));
        Command c1 = Command.build().onStart(() -> scheduler.cancel(c2));

        scheduler.schedule(c1);
        scheduler.schedule(c2);
        scheduler.update();

        assertFalse(secondStarted.get());
        assertFalse(scheduler.isScheduled(c2));
    }

    @Test
    void groupAllowsMultipleCommandNoneInstancesAndRejectsNullOptions() {
        assertDoesNotThrow(() -> parallel(Command.NONE, Command.NONE));
        assertDoesNotThrow(() -> race(Command.NONE, Command.NONE));
        assertThrows(NullPointerException.class, () -> Command.NONE.ifBusy(null));
        assertThrows(NullPointerException.class, () -> Command.build().requires((Object) null));
        assertThrows(NullPointerException.class, () -> select(() -> "a", Collections.singletonMap("a", null)));

        Map<String, Action> mutable = new HashMap<>();
        Object req = new Object();
        mutable.put("a", Command.build().doneWhen(() -> true).requires(req));
        Command selected = select(() -> "a", mutable);
        mutable.clear();
        assertTrue(selected.requirements().contains(req));
    }

    @Test
    void selectPreservesCustomMapLookupSemantics() {
        Scheduler scheduler = new Scheduler();
        AtomicBoolean ranSorted = new AtomicBoolean();
        Map<String, Action> caseInsensitive = new TreeMap<>(String.CASE_INSENSITIVE_ORDER);
        caseInsensitive.put("LOW", () -> ranSorted.set(true));
        Command sortedSelect = select(() -> "low", caseInsensitive);
        caseInsensitive.clear();

        scheduler.schedule(sortedSelect);
        scheduler.update();
        assertTrue(ranSorted.get());

        AtomicBoolean ranFirst = new AtomicBoolean();
        AtomicBoolean ranSecond = new AtomicBoolean();
        String k1 = new String("same");
        String k2 = new String("same");
        Map<String, Action> identity = new IdentityHashMap<>();
        identity.put(k1, () -> ranFirst.set(true));
        identity.put(k2, () -> ranSecond.set(true));
        Command identitySelect = select(() -> k2, identity);

        scheduler.schedule(identitySelect);
        scheduler.update();
        assertFalse(ranFirst.get());
        assertTrue(ranSecond.get());
    }

    @Test
    void preStartIsDoneDoesNotThrowOnParallelOrDeadline() {
        Command p = parallel(Command.NONE);
        Command d = deadline(Command.NONE);
        assertTrue(p.isDone());
        assertTrue(d.isDone());
    }
}
