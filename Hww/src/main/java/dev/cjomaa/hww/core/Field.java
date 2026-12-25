package dev.cjomaa.hww.core;

import dev.cjomaa.hww.utilities.FieldSymmetry;
import dev.cjomaa.hww.utilities.Pose;

import java.util.Objects;

/**
 * Alliance and field-symmetry value object (Tier 3 opt-in helper).
 */
public final class Field {
    private final Alliance alliance;
    private final FieldSymmetry symmetry;
    private final double redDriverHeading;

    public Field(Alliance alliance, FieldSymmetry symmetry, double redDriverHeading) {
        this.alliance = Objects.requireNonNull(alliance, "alliance");
        this.symmetry = Objects.requireNonNull(symmetry, "symmetry");
        this.redDriverHeading = redDriverHeading;
    }

    public Alliance alliance() {
        return alliance;
    }

    public FieldSymmetry symmetry() {
        return symmetry;
    }

    public Pose fromRed(Pose redPose) {
        Objects.requireNonNull(redPose, "redPose");
        return alliance == Alliance.RED ? redPose : symmetry.apply(redPose);
    }

    public Pose fromBlue(Pose bluePose) {
        Objects.requireNonNull(bluePose, "bluePose");
        return alliance == Alliance.BLUE ? bluePose : symmetry.apply(bluePose);
    }

    public double driverHeading() {
        return fromRed(new Pose(0, 0, redDriverHeading)).heading();
    }
}
