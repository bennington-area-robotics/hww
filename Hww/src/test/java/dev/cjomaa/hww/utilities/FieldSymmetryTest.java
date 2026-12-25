package dev.cjomaa.hww.utilities;

import org.junit.Test;

import static org.junit.Assert.*;

public class FieldSymmetryTest {

    @Test
    public void everySymmetryIsItsOwnInverse() {
        Pose sample = new Pose(-48, 12, 35);
        for (FieldSymmetry symmetry : FieldSymmetry.values()) {
            Pose roundTrip = symmetry.apply(symmetry.apply(sample));
            assertEquals(sample.x(), roundTrip.x(), 1e-6);
            assertEquals(sample.y(), roundTrip.y(), 1e-6);
            assertEquals(sample.heading(), roundTrip.heading(), 1e-6);
        }
    }

    @Test
    public void mirrorYReflectsYAndNegatesHeading() {
        Pose mapped = FieldSymmetry.MIRROR_Y.apply(new Pose(-24, 30, 45));
        assertEquals(-24, mapped.x(), 1e-6);
        assertEquals(-30, mapped.y(), 1e-6);
        assertEquals(-45, mapped.heading(), 1e-6);
    }

    @Test
    public void rotationalTurnsHalfTurnAboutOrigin() {
        Pose mapped = FieldSymmetry.ROTATIONAL.apply(new Pose(-24, 30, 45));
        assertEquals(24, mapped.x(), 1e-6);
        assertEquals(-30, mapped.y(), 1e-6);
        assertEquals(-135, mapped.heading(), 1e-6);
    }
}
