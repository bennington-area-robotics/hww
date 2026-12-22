package dev.cjomaa.hww.core;

import com.qualcomm.robotcore.hardware.HardwareMap;
import dev.cjomaa.hww.hardware.Hardware;
import dev.cjomaa.hww.utilities.FieldSymmetry;
import dev.cjomaa.hww.utilities.Pose;

import java.util.Objects;

/**
 * Shared hardware and mechanism definitions for {@link RobotTeleOp} and {@link RobotAuto}. At INIT, HWW
 * calls the constructor that accepts a {@link RobotContext} to create a new instance for this run. Hardware
 * lookup failures identify the missing device before {@code onInitialize()} runs.
 * <pre>{@code
 * public class MyRobot extends PedroRobot {          // or Robot, without Pedro
 *     public final SmartMotor intake;
 *
 *     public MyRobot(RobotContext context) {
 *         super(context, Constants::create);
 *         intake = hardware().motor("intake");
 *     }
 *
 *     @Override protected FieldSymmetry fieldSymmetry() { return FieldSymmetry.MIRROR_Y; }
 * }
 *
 * public abstract class MainTeleOp extends RobotTeleOp<MyRobot> { ... }   // robot.intake, robot.drive.lineTo(..)
 * }</pre>
 * Mechanisms operate in their own units, such as degrees or inches. Commands that depend on the field
 * position or alliance can use {@link #getPose()} and {@link #getAlliance()} here and declare the mechanisms
 * they require.
 */
public abstract class Robot {
    private final RobotContext context;

    protected Robot(RobotContext context) {
        this.context = Objects.requireNonNull(context, "context");
    }

    protected final Hardware hardware() {
        return context.hardware();
    }

    /** The SDK hardware map, for libraries that need it, such as Pedro's {@code Constants.create(hardwareMap())}. */
    protected final HardwareMap hardwareMap() {
        return context.hardwareMap();
    }

    /** Returns this opmode's {@link Display} for telemetry and logging. */
    protected final Display display() {
        return context.display();
    }

    /** The alliance this opmode run plays for. */
    public final Alliance getAlliance() {
        return context.getAlliance();
    }

    /** Runs every loop after start, before the opmode's {@code onTick()}. */
    public void update() {
    }

    /** The framework's step each loop; {@link PedroRobot} updates its follower first. */
    void frameworkUpdate(boolean started) {
        if (started) {
            update();
        }
    }

    /** Framework cleanup when the opmode ends, after commands are canceled. */
    void frameworkStop() {
    }

    /** @return the estimated field pose, or {@code null} if the robot does not track its pose */
    public Pose getPose() {
        return null;
    }

    /**
     * Sets the estimated field pose, for example at the start of autonomous. The default implementation does
     * nothing. Robots with localization override this method and {@link #getPose()}.
     */
    public void setPose(Pose pose) {
    }

    /**
     * Defines the field transformation between alliances. The default is {@code null}, which causes
     * {@link #fromRed} and {@link #fromBlue} to throw even on the original alliance.
     */
    protected FieldSymmetry fieldSymmetry() {
        return null;
    }

    /**
     * Maps a red-alliance pose to the current alliance. For an entire path, use
     * {@code robot.drive.fromRed()} on a {@link PedroRobot}.
     * @return {@code redPose} on red or its transformation under {@link #fieldSymmetry()} on blue
     * @throws IllegalStateException if the robot has no field symmetry
     */
    public final Pose fromRed(Pose redPose) {
        return forAlliance(Alliance.RED, redPose);
    }

    /**
     * Defines forward for field-centric driving on red, in field degrees. For example, {@code 90} means the
     * drivers face positive Y. {@link #driverHeading()} derives blue's heading from {@link #fieldSymmetry()}
     * and throws if either setting is missing.
     */
    protected double redDriverHeading() {
        return Double.NaN;
    }

    /** @return the field heading this run's drivers face, in degrees; see {@link #redDriverHeading()}. */
    public final double driverHeading() {
        double red = redDriverHeading();
        if (Double.isNaN(red)) {
            throw new IllegalStateException(getClass().getSimpleName() + " doesn't say which way its drivers face, "
                    + "so field-centric driving can't tell which way is forward. Override redDriverHeading() in "
                    + getClass().getSimpleName() + ", e.g. to return 90 if red's drivers face +y.");
        }
        return fromRed(new Pose(0, 0, red)).heading();
    }

    /**
     * @return {@code bluePose} on blue or its transformation under {@link #fieldSymmetry()} on red
     * @throws IllegalStateException if the robot has no field symmetry
     */
    public final Pose fromBlue(Pose bluePose) {
        return forAlliance(Alliance.BLUE, bluePose);
    }

    private Pose forAlliance(Alliance writtenFor, Pose pose) {
        Objects.requireNonNull(pose, "pose");
        FieldSymmetry symmetry = fieldSymmetry();
        if (symmetry == null) {
            throw new IllegalStateException(getClass().getSimpleName() + " doesn't say how the field maps between "
                    + "alliances, so a pose can't be moved to the other side. Override fieldSymmetry() in "
                    + getClass().getSimpleName() + ", e.g. to return FieldSymmetry.MIRROR_Y.");
        }
        return getAlliance() == writtenFor ? pose : symmetry.apply(pose);
    }
}
