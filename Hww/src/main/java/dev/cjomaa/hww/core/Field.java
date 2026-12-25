package dev.cjomaa.hww.core;

import dev.cjomaa.hww.utilities.FieldSymmetry;
import dev.cjomaa.hww.utilities.Pose;

import java.util.Objects;

/**
 * Alliance and field-symmetry configuration as a plain value object (no {@code Robot} inheritance).
 * <pre>{@code
 * Field field = new Field(alliance, FieldSymmetry.MIRROR_Y, 90);
 * Pose start = field.fromRed(new Pose(-60, 12, 0));
 * double forward = field.driverHeading();
 * }</pre>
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

    /** Maps a red-alliance pose to this run's alliance. */
    public Pose fromRed(Pose redPose) {
        Objects.requireNonNull(redPose, "redPose");
        return alliance == Alliance.RED ? redPose : symmetry.apply(redPose);
    }

    /** Maps a blue-alliance pose to this run's alliance. */
    public Pose fromBlue(Pose bluePose) {
        Objects.requireNonNull(bluePose, "bluePose");
        return alliance == Alliance.BLUE ? bluePose : symmetry.apply(bluePose);
    }

    /** @return the field heading this run's drivers face, in degrees. */
    public double driverHeading() {
        return fromRed(new Pose(0, 0, redDriverHeading)).heading();
    }
}
