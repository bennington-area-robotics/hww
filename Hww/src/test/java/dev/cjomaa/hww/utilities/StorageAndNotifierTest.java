package dev.cjomaa.hww.utilities;

import android.content.SharedPreferences;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import java.util.Collections;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyString;
import static org.mockito.Mockito.*;

class StorageAndNotifierTest {
    @AfterEach
    void tearDown() {
        PersistentStorage.initForTest(null);
    }

    @Test
    void persistentStorageHandlesNanDoubleCorruptJsonAndDefensiveStringSet() {
        Map<String, Object> store = new HashMap<>();
        SharedPreferences prefs = mock(SharedPreferences.class);
        when(prefs.edit()).thenAnswer(inv -> {
            SharedPreferences.Editor ed = mock(SharedPreferences.Editor.class);
            Map<String, Object> pending = new HashMap<>();
            when(ed.putString(anyString(), any())).thenAnswer(i -> {
                pending.put(i.getArgument(0), i.getArgument(1));
                return ed;
            });
            when(ed.putStringSet(anyString(), any())).thenAnswer(i -> {
                pending.put(i.getArgument(0), i.getArgument(1));
                return ed;
            });
            doAnswer(i -> {
                store.putAll(pending);
                return null;
            }).when(ed).apply();
            return ed;
        });
        when(prefs.getString(anyString(), any())).thenAnswer(inv -> {
            Object v = store.get(inv.getArgument(0));
            return v == null ? inv.getArgument(1) : (String) v;
        });
        when(prefs.getStringSet(anyString(), any())).thenAnswer(inv -> {
            Object v = store.get(inv.getArgument(0));
            @SuppressWarnings("unchecked")
            Set<String> s = v == null ? inv.getArgument(1) : (Set<String>) v;
            return s;
        });

        PersistentStorage.initForTest(prefs);

        // Fresh Editor per write + NaN default & value work without Gson crash
        assertTrue(Double.isNaN(PersistentStorage.getDouble("missing", Double.NaN)));
        PersistentStorage.saveDouble("d", 3.5);
        assertEquals(3.5, PersistentStorage.getDouble("d", Double.NaN), 1e-9);
        PersistentStorage.saveDouble("nan", Double.NaN);
        assertTrue(Double.isNaN(PersistentStorage.getDouble("nan", 0.0)));
        verify(prefs, times(2)).edit();

        // Corrupt JSON returns null instead of crashing INIT
        store.put("badObj", "{not valid json");
        assertNull(PersistentStorage.getObject("badObj", Pose.class));

        // getStringSet returns a defensive copy
        Set<String> backing = new HashSet<>(Collections.singleton("a"));
        store.put("tags", backing);
        Set<String> returned = PersistentStorage.getStringSet("tags", Collections.emptySet());
        returned.add("mutated");
        assertFalse(backing.contains("mutated"));
    }

    @Test
    void notifierPreservesInterruptFlagAndWakesMultipleWaiters() throws InterruptedException {
        Notifier notifier = new Notifier();
        AtomicBoolean interruptPreserved = new AtomicBoolean();
        Thread interrupted = new Thread(() -> {
            Thread.currentThread().interrupt();
            notifier.await(500);
            interruptPreserved.set(Thread.currentThread().isInterrupted());
        });
        interrupted.start();
        interrupted.join(2_000);
        assertTrue(interruptPreserved.get());

        CountDownLatch woke = new CountDownLatch(2);
        Thread t1 = new Thread(() -> {
            notifier.await(2_000);
            woke.countDown();
        });
        Thread t2 = new Thread(() -> {
            notifier.await(2_000);
            woke.countDown();
        });
        t1.start();
        t2.start();
        Thread.sleep(50);
        notifier.notifyWaitingThreads();
        assertTrue(woke.await(2, TimeUnit.SECONDS));
    }
}
