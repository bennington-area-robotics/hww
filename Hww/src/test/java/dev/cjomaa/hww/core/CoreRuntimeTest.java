package dev.cjomaa.hww.core;

import org.firstinspires.ftc.robotcore.external.Func;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicLong;
import java.util.concurrent.atomic.AtomicReference;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyString;
import static org.mockito.Mockito.*;

class CoreRuntimeTest {
    @Test
    void hookWatchdogPreservesOuterLimitAfterNestedHook() {
        List<String> warnings = new ArrayList<>();
        AtomicLong nanos = new AtomicLong(0);
        HookWatchdog watchdog = new HookWatchdog(warnings::add, nanos::get);

        watchdog.enter("onInitialize", 10_000);
        nanos.addAndGet(500_000_000L);
        watchdog.enter("beforeTick", 1_000);
        watchdog.exit();

        // 5 seconds into onInitialize must NOT trigger the inner hook's 1 s limit
        nanos.addAndGet(5_000_000_000L);
        watchdog.check();
        assertTrue(warnings.isEmpty());

        // Past 10 seconds should warn once for onInitialize
        nanos.addAndGet(6_000_000_000L);
        watchdog.check();
        watchdog.check();
        assertEquals(1, warnings.size());
        assertTrue(warnings.get(0).contains("onInitialize"));
        assertTrue(warnings.get(0).contains("10 s"));
    }

    @Test
    void displaySamplesShowSupplierOncePerUpdateAcrossDriverStationAndPanels() {
        Telemetry ds = mock(Telemetry.class);
        AtomicReference<Func<?>> renderer = new AtomicReference<>();
        when(ds.addData(anyString(), any(Func.class))).thenAnswer(inv -> {
            renderer.set(inv.getArgument(1));
            return null;
        });
        when(ds.update()).thenAnswer(inv -> {
            if (renderer.get() != null) {
                renderer.get().value();
            }
            return true;
        });

        List<String> panelsKeys = new ArrayList<>();
        Display.Panels panels = new Display.Panels() {
            @Override
            public void addData(String key, Object value) {
                panelsKeys.add(key + "=" + value);
            }

            @Override
            public void addLine(String line) {
            }

            @Override
            public void update() {
            }
        };

        Display display = new Display(ds, panels, (level, message) -> {});
        AtomicInteger calls = new AtomicInteger();
        display.show("Count", calls::incrementAndGet);

        display.update();

        assertEquals(1, calls.get());
        assertEquals(1, panelsKeys.size());
        assertEquals("Count=1", panelsKeys.get(0));
    }

    @Test
    void displayHandlesNullLogMessageAndClearsDebugOnlyOnPut() {
        Display display = new Display(null, null, (level, message) -> {});
        display.log.info((String) null);
        display.debug("Mode", () -> "secret");
        display.put("Mode", "visible");

        String html = display.renderDriverStation();
        assertTrue(html.contains("Mode: visible"));
        assertTrue(html.contains("null"));
    }
}
