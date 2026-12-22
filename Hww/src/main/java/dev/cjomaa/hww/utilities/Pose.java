package dev.cjomaa.hww.utilities;

import androidx.annotation.NonNull;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.Locale;
import java.util.Objects;

/**
 * An immutable pose with distances in inches and angles in degrees, normalized to [-180, 180).
 * For a field pose, {@link #plusX} moves along the field's x axis. {@link #transformBy} applies
 * an offset in the pose's own frame.
 * <pre>{@code
 * Pose robot = new Pose(10, 20, 90);
 * Pose alongFieldX = robot.plusX(12);                   // (22, 20), heading 90°
 * Pose alongRobotX = robot.transformBy(new Pose(12, 0)); // (10, 32), heading 90°
 * }</pre>
 * Use {@link #from(Pose2D)} or {@link #from(Pose3D)} for FTC SDK poses, and {@link #fromPedro}
 * or {@link #toPedro()} for Pedro Pathing.
 * <p><b>Field coordinates</b>
 * <pre>
 *                               ,_,
 *                               |_/
 *                               ||
 *                             +-|_/-------------------------------------------------+
 *                            /#+||-------------------------------------------------/|
 *                           /#/ || _/                                       /     /#|    ___________
 *             ___________  /#/  _/‾              +z   -x                   /     /#/    /          /
 *            /          / /#/‾‾                   |   /                    \    /#/    /          /
 *           /          / /#/                      |  /                      \  /#/    /          /
 *          /          / /#/                       | /                        \/#/    /          /
 *         /          / /#/                        |/                         /#/    /   BLUE   /
 *        /   RED    / /#/          -y ____________|____________ +y          /#/    /          /
 *       /          / /#/                         /               _,_,      /#/    /          /
 *      /          / /#/ \                       /                \|./     /#/    /          /
 *     /          / /#/   \                     /                 _| |    /#/    /          /
 *    /          / /#/     \                   /                  \|./   /#/    /__________/
 *   /          / /#/      /                 +x                    | |_./#/
 *  /__________/ +--------+----------------------------------------+-+-+#/
 *               |/      /                                       / | | |/
 *               +-----------------------------------------------------+
 *  </pre>
 *  <p><b>Orientation</b>
 *  <pre>
 *              &#x293A; yaw (heading)
 *              |
 *              |  / &#x2197; forward &#x2197;
 *              | /
 *              |/
 *    __________|__________ &#x2939; pitch
 *             /
 *            /
 *           /
 *          &#x21B6; roll
 *  </pre>
 */
public class Pose {
    private final double x, y, z;
    private final double yaw, pitch, roll;
    private final long acquisitionTime;

    private Pose(double x, double y, double z, double yaw, double pitch, double roll,
                 AngleUnit angleUnit, DistanceUnit distanceUnit, long acquisitionTime) {
        Objects.requireNonNull(angleUnit, "angleUnit");
        Objects.requireNonNull(distanceUnit, "distanceUnit");
        this.x = cleanZero(DistanceUnit.INCH.fromUnit(distanceUnit, x));
        this.y = cleanZero(DistanceUnit.INCH.fromUnit(distanceUnit, y));
        this.z = cleanZero(DistanceUnit.INCH.fromUnit(distanceUnit, z));
        this.yaw = cleanZero(AngleUnit.normalizeDegrees(AngleUnit.DEGREES.fromUnit(angleUnit, yaw)));
        this.pitch = cleanZero(AngleUnit.normalizeDegrees(AngleUnit.DEGREES.fromUnit(angleUnit, pitch)));
        this.roll = cleanZero(AngleUnit.normalizeDegrees(AngleUnit.DEGREES.fromUnit(angleUnit, roll)));
        this.acquisitionTime = acquisitionTime;
    }

    private static double cleanZero(double value) {
        return value == 0.0 ? 0.0 : value;
    }

    public static Pose from(Pose2D navPose) {
        Objects.requireNonNull(navPose, "navPose");
        return new Pose(
                navPose.getX(DistanceUnit.INCH),
                navPose.getY(DistanceUnit.INCH),
                0,
                navPose.getHeading(AngleUnit.DEGREES),
                0,
                0,
                AngleUnit.DEGREES,
                DistanceUnit.INCH,
                0
        );
    }

    public static Pose from(Pose3D navPose3D) {
        Objects.requireNonNull(navPose3D, "navPose3D");
        Position position = Objects.requireNonNull(navPose3D.getPosition(), "navPose3D.getPosition()");
        YawPitchRollAngles angles = Objects.requireNonNull(navPose3D.getOrientation(), "navPose3D.getOrientation()");
        return new Pose(
                position.x,
                position.y,
                position.z,
                angles.getYaw(AngleUnit.DEGREES),
                angles.getPitch(AngleUnit.DEGREES),
                angles.getRoll(AngleUnit.DEGREES),
                AngleUnit.DEGREES,
                position.unit,
                position.acquisitionTime
        );
    }

    public Pose(double xInches, double yInches, double headingDegrees) {
        this(
                xInches,
                yInches,
                0,
                headingDegrees,
                0,
                0,
                AngleUnit.DEGREES,
                DistanceUnit.INCH,
                0
        );
    }

    public Pose(double xInches, double yInches, double zInches,
                double yawDegrees, double pitchDegrees, double rollDegrees) {
        this(
                xInches,
                yInches,
                zInches,
                yawDegrees,
                pitchDegrees,
                rollDegrees,
                AngleUnit.DEGREES,
                DistanceUnit.INCH,
                0
        );
    }

    public Pose(double xInches, double yInches) {
        this(xInches, yInches, 0);
    }

    /**
     * Converts a Pedro Pathing pose. Pedro poses use the same axes and origin as the localizer that
     * produced them, so only units change: x and y stay in inches (this repo's Pinpoint config sets
     * Pedro's distance unit to inches) and heading goes from radians to degrees.
     */
    public static Pose fromPedro(com.pedropathing.math.Pose pedroPose) {
        Objects.requireNonNull(pedroPose, "pedroPose");
        return new Pose(pedroPose.x(), pedroPose.y(), 0, pedroPose.heading(), 0, 0,
                AngleUnit.RADIANS, DistanceUnit.INCH, 0);
    }

    /**
     * Creates a 2D pose from values in any units, e.g.
     * {@code Pose.of(DistanceUnit.METER, 1.2, 0.5, AngleUnit.RADIANS, Math.PI / 2)}.
     */
    public static Pose of(DistanceUnit distanceUnit, double x, double y, AngleUnit angleUnit, double heading) {
        return of(distanceUnit, x, y, 0, angleUnit, heading, 0, 0);
    }

    /** Creates a 3D pose from values in any units. */
    public static Pose of(DistanceUnit distanceUnit, double x, double y, double z,
                          AngleUnit angleUnit, double yaw, double pitch, double roll) {
        return new Pose(x, y, z, yaw, pitch, roll, angleUnit, distanceUnit, 0);
    }

    /**
     * @return the x coordinate in inches.
     */
    public double x() {
        return x;
    }

    /**
     * @return the y coordinate in inches.
     */
    public double y() {
        return y;
    }

    /**
     * @return the z coordinate in inches.
     */
    public double z() {
        return z;
    }

    /**
     * @return the yaw angle in degrees.
     * @apiNote equivalent to heading()
     */
    public double yaw() {
        return yaw;
    }

    /**
     * @return the heading angle in degrees.
     * @apiNote equivalent to yaw()
     */
    public double heading() {
        return yaw;
    }

    /**
     * @return the pitch angle in degrees.
     */
    public double pitch() {
        return pitch;
    }

    /**
     * @return the roll angle in degrees.
     */
    public double roll() {
        return roll;
    }

    /**
     * @param unit the distance unit to return the coordinate in
     * @return the x coordinate in the provided distance unit.
     */
    public double x(DistanceUnit unit) {
        return unit.fromUnit(DistanceUnit.INCH, x);
    }

    /**
     * @param unit the distance unit to return the coordinate in
     * @return the y coordinate in the provided distance unit.
     */
    public double y(DistanceUnit unit) {
        return unit.fromUnit(DistanceUnit.INCH, y);
    }

    /**
     * @param unit the distance unit to return the coordinate in
     * @return the z coordinate in the provided distance unit.
     */
    public double z(DistanceUnit unit) {
        return unit.fromUnit(DistanceUnit.INCH, z);
    }

    /**
     * @param unit the angle unit to return the angle in
     * @return the yaw angle in the provided angle unit.
     * @apiNote equivalent to heading(unit)
     */
    public double yaw(AngleUnit unit) {
        return unit.fromUnit(AngleUnit.DEGREES, yaw);
    }

    /**
     * @param unit the angle unit to return the angle in
     * @return the heading angle in the provided angle unit.
     * @apiNote equivalent to yaw(unit)
     */
    public double heading(AngleUnit unit) {
        return unit.fromUnit(AngleUnit.DEGREES, yaw);
    }

    /**
     * @param unit the angle unit to return the angle in
     * @return the pitch angle in the provided angle unit.
     */
    public double pitch(AngleUnit unit) {
        return unit.fromUnit(AngleUnit.DEGREES, pitch);
    }

    /**
     * @param unit the angle unit to return the angle in
     * @return the roll angle in the provided angle unit.
     */
    public double roll(AngleUnit unit) {
        return unit.fromUnit(AngleUnit.DEGREES, roll);
    }

    /**
     * Creates a new Pose with the specified offsets added to the current pose. Offsets are along
     * the field axes, not rotated by this pose's heading. The acquisition time is kept.
     *
     * @param xOffsetInches     The offset to add to the x coordinate (in inches).
     * @param yOffsetInches     The offset to add to the y coordinate (in inches).
     * @param zOffsetInches     The offset to add to the z coordinate (in inches).
     * @param yawOffsetDegrees  The offset to add to the yaw angle (in degrees).
     * @param pitchOffsetDegrees The offset to add to the pitch angle (in degrees).
     * @param rollOffsetDegrees  The offset to add to the roll angle (in degrees).
     * @return A new Pose with the updated values.
     */
    public Pose withOffset(double xOffsetInches, double yOffsetInches, double zOffsetInches,
                           double yawOffsetDegrees, double pitchOffsetDegrees, double rollOffsetDegrees) {
        return new Pose(
                x + xOffsetInches, y + yOffsetInches, z + zOffsetInches,
                yaw + yawOffsetDegrees, pitch + pitchOffsetDegrees, roll + rollOffsetDegrees,
                AngleUnit.DEGREES, DistanceUnit.INCH, acquisitionTime
        );
    }

    /**
     * @param xOffsetInches The amount to add to the x coordinate (in inches).
     * @return A new Pose with the x coordinate offset by the given amount.
     */
    public Pose plusX(double xOffsetInches) {
        return withOffset(xOffsetInches, 0, 0, 0, 0, 0);
    }

    /**
     * @param yOffsetInches The amount to add to the y coordinate (in inches).
     * @return A new Pose with the y coordinate offset by the given amount.
     */
    public Pose plusY(double yOffsetInches) {
        return withOffset(0, yOffsetInches, 0, 0, 0, 0);
    }

    /**
     * @param zOffsetInches The amount to add to the z coordinate (in inches).
     * @return A new Pose with the z coordinate offset by the given amount.
     */
    public Pose plusZ(double zOffsetInches) {
        return withOffset(0, 0, zOffsetInches, 0, 0, 0);
    }

    /**
     * @param yawOffsetDegrees The amount to add to the yaw (heading) angle (in degrees).
     * @return A new Pose with the yaw angle offset by the given amount.
     */
    public Pose plusYaw(double yawOffsetDegrees) {
        return withOffset(0, 0, 0, yawOffsetDegrees, 0, 0);
    }

    /**
     * @param pitchOffsetDegrees The amount to add to the pitch angle (in degrees).
     * @return A new Pose with the pitch angle offset by the given amount.
     */
    public Pose plusPitch(double pitchOffsetDegrees) {
        return withOffset(0, 0, 0, 0, pitchOffsetDegrees, 0);
    }

    /**
     * @param rollOffsetDegrees The amount to add to the roll angle (in degrees).
     * @return A new Pose with the roll angle offset by the given amount.
     */
    public Pose plusRoll(double rollOffsetDegrees) {
        return withOffset(0, 0, 0, 0, 0, rollOffsetDegrees);
    }

    /**
     * Treats {@code offset} as a pose measured in this pose's own frame (its axes turned by this
     * pose's yaw, pitch and roll) and returns where it is in the frame this pose is measured in.
     * <p>
     * For example, {@code robotPose.transformBy(cameraOnRobot)} gives the camera's field pose,
     * and {@code robotPose.transformBy(new Pose(12, 0))} is the point 12 inches along the robot's
     * x axis, wherever the robot is facing. Unlike {@link #withOffset}, the offset turns with the pose.
     * <p>
     * Rotations follow the SDK's {@link YawPitchRollAngles} convention (yaw about z, then pitch
     * about the new x, then roll about the new y), so this matches poses from the SDK, webcam
     * AprilTags and the Limelight. The result keeps this pose's acquisition time.
     *
     * @see #relativeTo(Pose)
     */
    public Pose transformBy(Pose offset) {
        double[][] rotation = rotationMatrix();
        double[] shift = multiply(rotation, new double[]{offset.x, offset.y, offset.z});
        return fromMatrix(
                x + shift[0], y + shift[1], z + shift[2],
                multiply(rotation, offset.rotationMatrix()),
                acquisitionTime);
    }

    /**
     * The inverse of {@link #transformBy}: expresses this pose in {@code origin}'s own frame.
     * For example, {@code tagPose.relativeTo(robotPose)} is where the tag is from the robot's point
     * of view. {@code origin.transformBy(pose.relativeTo(origin))} gives back {@code pose}, apart
     * from rounding. The result keeps this pose's acquisition time.
     */
    public Pose relativeTo(Pose origin) {
        double[][] inverse = transpose(origin.rotationMatrix());
        double[] position = multiply(inverse, new double[]{x - origin.x, y - origin.y, z - origin.z});
        return fromMatrix(
                position[0], position[1], position[2],
                multiply(inverse, rotationMatrix()),
                acquisitionTime);
    }

    /** Rotation matrix for intrinsic yaw (z), then pitch (x), then roll (y): Rz * Rx * Ry. */
    private double[][] rotationMatrix() {
        double cy = Math.cos(Math.toRadians(yaw)), sy = Math.sin(Math.toRadians(yaw));
        double cp = Math.cos(Math.toRadians(pitch)), sp = Math.sin(Math.toRadians(pitch));
        double cr = Math.cos(Math.toRadians(roll)), sr = Math.sin(Math.toRadians(roll));
        return new double[][]{
                {cy * cr - sy * sp * sr, -sy * cp, cy * sr + sy * sp * cr},
                {sy * cr + cy * sp * sr, cy * cp, sy * sr - cy * sp * cr},
                {-cp * sr, sp, cp * cr}
        };
    }

    /** Builds a pose from a position and a rotation matrix of the form {@link #rotationMatrix()} returns. */
    private static Pose fromMatrix(double x, double y, double z, double[][] r, long acquisitionTime) {
        double pitch = Math.asin(Math.max(-1, Math.min(1, r[2][1])));
        double yaw;
        double roll;
        if (Math.abs(r[2][1]) < 1 - 1e-9) {
            yaw = Math.atan2(-r[0][1], r[1][1]);
            roll = Math.atan2(-r[2][0], r[2][2]);
        } else {
            // Pitch of +/-90 degrees: yaw and roll turn about the same axis, so put it all in yaw.
            yaw = Math.atan2(r[1][0], r[0][0]);
            roll = 0;
        }
        return new Pose(x, y, z, yaw, pitch, roll, AngleUnit.RADIANS, DistanceUnit.INCH, acquisitionTime);
    }

    private static double[][] multiply(double[][] a, double[][] b) {
        double[][] result = new double[3][3];
        for (int row = 0; row < 3; row++) {
            for (int col = 0; col < 3; col++) {
                result[row][col] = a[row][0] * b[0][col] + a[row][1] * b[1][col] + a[row][2] * b[2][col];
            }
        }
        return result;
    }

    private static double[] multiply(double[][] a, double[] v) {
        return new double[]{
                a[0][0] * v[0] + a[0][1] * v[1] + a[0][2] * v[2],
                a[1][0] * v[0] + a[1][1] * v[1] + a[1][2] * v[2],
                a[2][0] * v[0] + a[2][1] * v[1] + a[2][2] * v[2]
        };
    }

    private static double[][] transpose(double[][] a) {
        return new double[][]{
                {a[0][0], a[1][0], a[2][0]},
                {a[0][1], a[1][1], a[2][1]},
                {a[0][2], a[1][2], a[2][2]}
        };
    }

    /**
     * Calculates the Euclidean distance between this Pose and another Pose.
     *
     * @param otherPose The Pose to calculate the distance to.
     * @return The distance to the other Pose in inches.
     */
    public double distanceTo(Pose otherPose) {
        double dx = otherPose.x - x;
        double dy = otherPose.y - y;
        double dz = otherPose.z - z;
        return Math.sqrt(Math.pow(dx, 2) + Math.pow(dy, 2) + Math.pow(dz, 2));
    }

    /**
     * @return this pose dropped onto the field plane: the same x, y and yaw, with z, pitch and roll
     * set to 0. Keeps the acquisition time. Useful for turning a camera or 3D estimate into a robot
     * pose for 2D code.
     */
    public Pose flatten() {
        return new Pose(x, y, 0, yaw, 0, 0, AngleUnit.DEGREES, DistanceUnit.INCH, acquisitionTime);
    }

    /** This pose with a new x, y and heading, keeping z, pitch, roll and the acquisition time. */
    Pose mapped(double xInches, double yInches, double headingDegrees) {
        return new Pose(xInches, yInches, z, headingDegrees, pitch, roll,
                AngleUnit.DEGREES, DistanceUnit.INCH, acquisitionTime);
    }

    /**
     * @return the distance to the other pose on the field plane, ignoring z, in inches.
     */
    public double distanceTo2D(Pose otherPose) {
        return Math.hypot(otherPose.x - x, otherPose.y - y);
    }

    /**
     * @return the field direction from this pose's position to the other's, in degrees, measured
     * like yaw (0 along +x, counter-clockwise positive), in [-180, 180). A pose with this yaw faces
     * the other. 0 if the positions are the same.
     */
    public double angleTo(Pose otherPose) {
        Objects.requireNonNull(otherPose, "otherPose");
        double dx = otherPose.x - x;
        double dy = otherPose.y - y;
        if (dx == 0 && dy == 0) {
            return 0.0;
        }
        return cleanZero(AngleUnit.normalizeDegrees(Math.toDegrees(Math.atan2(dy, dx))));
    }

    /**
     * @return how far this pose would have to turn to face the other pose, in degrees, in
     * [-180, 180). Positive is counter-clockwise. Uses yaw only, on the field plane.
     */
    public double bearingTo(Pose otherPose) {
        return AngleUnit.normalizeDegrees(angleTo(otherPose) - yaw);
    }

    /**
     * @return how far this pose would have to turn to match the other pose's heading, in degrees,
     * in [-180, 180). Positive is counter-clockwise.
     */
    public double headingDifferenceTo(Pose otherPose) {
        return AngleUnit.normalizeDegrees(otherPose.yaw - yaw);
    }

    /**
     * @return this pose as a Pedro Pathing pose: x and y in inches, heading in radians. Drops z,
     * pitch and roll, like {@link #flatten()}.
     */
    public com.pedropathing.math.Pose toPedro() {
        return new com.pedropathing.math.Pose(x, y, Math.toRadians(yaw));
    }

    /**
     * Converts this Pose into an FTC Navigation Pose2D, dropping z, pitch and roll.
     *
     * @return A {@link Pose2D} representation of this Pose.
     */
    public Pose2D toPose2D() {
        return new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.DEGREES, yaw);
    }

    /**
     * Converts this Pose into an FTC Navigation Pose3D.
     *
     * @return A {@link Pose3D} representation of this Pose.
     */
    public Pose3D toPose3D() {
        return new Pose3D(new Position(DistanceUnit.INCH, x, y, z, acquisitionTime),
                new YawPitchRollAngles(AngleUnit.DEGREES, yaw, pitch, roll, acquisitionTime));
    }

    /**
     * @return A {@link Position} object representing this Pose's position.
     */
    public Position getPosition() {
        return new Position(DistanceUnit.INCH, x, y, z, acquisitionTime);
    }

    /**
     * @return A {@link YawPitchRollAngles} object representing this Pose's orientation.
     */
    public YawPitchRollAngles getAngles() {
        return new YawPitchRollAngles(AngleUnit.DEGREES, yaw, pitch, roll, acquisitionTime);
    }

    /**
     * @return when the reading this pose came from was taken, as {@link System#nanoTime()}, or 0
     * if unknown (poses built from numbers or from a {@link Pose2D}).
     */
    public long getAcquisitionTime() {
        return acquisitionTime;
    }

    /**
     * Poses are equal when their position and orientation match exactly; the acquisition time is
     * ignored.
     */
    @Override
    public boolean equals(Object obj) {
        if (this == obj) {
            return true;
        }
        if (!(obj instanceof Pose)) {
            return false;
        }
        Pose other = (Pose) obj;
        return Double.compare(x, other.x) == 0
                && Double.compare(y, other.y) == 0
                && Double.compare(z, other.z) == 0
                && Double.compare(yaw, other.yaw) == 0
                && Double.compare(pitch, other.pitch) == 0
                && Double.compare(roll, other.roll) == 0;
    }

    @Override
    public int hashCode() {
        return Objects.hash(x, y, z, yaw, pitch, roll);
    }

    /**
     * @return the pose to 1 decimal place, inches and degrees, e.g. {@code (x=12.0, y=-34.5, heading=90.0)}
     * on the field plane, or with z, yaw, pitch and roll when any of z, pitch or roll isn't 0.
     */
    @NonNull
    @Override
    public String toString() {
        if (z == 0 && pitch == 0 && roll == 0) {
            return String.format(Locale.ROOT, "(x=%.1f, y=%.1f, heading=%.1f)", x, y, yaw);
        }
        return String.format(Locale.ROOT, "(x=%.1f, y=%.1f, z=%.1f, yaw=%.1f, pitch=%.1f, roll=%.1f)",
                x, y, z, yaw, pitch, roll);
    }
}
