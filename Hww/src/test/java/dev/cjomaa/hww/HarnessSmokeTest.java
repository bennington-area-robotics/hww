package dev.cjomaa.hww;

import org.junit.jupiter.api.Test;

import java.util.function.DoubleSupplier;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

class HarnessSmokeTest {
    @Test
    void junitAndMockitoRunOnJvm() {
        DoubleSupplier supplier = mock(DoubleSupplier.class);
        when(supplier.getAsDouble()).thenReturn(42.0);
        assertEquals(42.0, supplier.getAsDouble());
    }
}
