package dev.cjomaa.hww.core;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.junit.Test;

import static org.junit.Assert.*;

public class SmartGamepadTest {

    @Test
    public void savedReferenceReflectsUpdatesAndDetectsSingleLoopEdges() {
        Gamepad sdk = new Gamepad();
        sdk.a = true; // held before INIT

        SmartGamepad gamepad = new SmartGamepad(sdk);
        SmartGamepad savedRef = gamepad;

        // Held during INIT does not false-trigger aPressed().
        assertTrue(savedRef.a);
        assertFalse(savedRef.aPressed());

        // Release A -> aReleased() fires for one loop only.
        sdk.a = false;
        gamepad.update();
        assertFalse(savedRef.a);
        assertTrue(savedRef.aReleased());

        gamepad.update();
        assertFalse(savedRef.aReleased());

        // Press B -> saved reference sees the update and a one-loop rising edge.
        sdk.b = true;
        gamepad.update();
        assertTrue(savedRef.b);
        assertTrue(savedRef.bPressed());

        gamepad.update();
        assertTrue(savedRef.b);
        assertFalse(savedRef.bPressed());
    }
}
