package dev.cjomaa.hww.drive;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import dev.cjomaa.hww.commands.Command;
import dev.cjomaa.hww.core.Robot;
import dev.cjomaa.hww.utilities.Pose;

import java.util.Collections;
import java.util.Objects;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.UnaryOperator;

/**
 * Creates Pedro Pathing 3 drive commands using HWW poses. A {@link dev.cjomaa.hww.core.PedroRobot} exposes
 * this object as {@code robot.drive}. Each {@link DrivePath} starts at the follower's estimated pose when
 * the command starts.
 * <pre>{@code
 * robot.drive.lineTo(SCORE)                       // straight there, turning to SCORE's heading
 *
 * robot.drive.fromRed()                           // these poses are red's, mapped on blue
 *         .lineTo(PICKUP).backwards()
 *         .curveTo(SCORE, CONTROL).tangent()
 *         .lineTo(PARK).facing(GOAL).maxSpeed(30) // one smooth path, stopping only at PARK
 * }</pre>
 * In teleop, register driver control as the default command. Scheduling a path or {@link #turnTo(double)}
 * interrupts manual driving. The scheduler restarts the default when the drive is free.
 * <pre>{@code
 * setDefault(robot.drive.fieldCentric(() -> -gamepad1.leftStickY, () -> -gamepad1.leftStickX, () -> -gamepad1.rightStickX));
 * if (gamepad1.optionPressed()) robot.drive.resetHeading();    // in onTick: robot faces away from the driver
 * }</pre>
 * {@link #turnPowerTo} and {@link #turnPowerToward} compute turn power while the driver controls
 * translation. For example,
 * {@code () -> gamepad1.rightBumper ? robot.drive.turnPowerToward(robot.nearestGoal()) : -gamepad1.rightStickX}
 * switches between automatic aiming and manual turning.
 * <p>
 * All drive commands require this instance. Custom commands that control the follower should declare
 * {@code .requires(robot.drive)} to participate in the same conflict checks. {@link #follow(Path)} accepts
 * paths built directly with Pedro's API.
 */
public final class PedroDrive {
    /** Maximum interval between {@link #turnPowerTo} calculations before the heading controllers reset. */
    static final double RESTART_AFTER_SECONDS = 0.1;

    /** The Pedro follower. A {@code PedroRobot} updates it every loop; don't call {@code update()} on it yourself. */
    public final Follower follower;
    private final Robot robot;
    private long lastTurnPowerNanos;
    private boolean hasTurnPowerTime;

    /** Constructs the drive that {@link dev.cjomaa.hww.core.PedroRobot} exposes as {@code robot.drive}. */
    public PedroDrive(Follower follower, Robot robot) {
        this.follower = Objects.requireNonNull(follower, "follower");
        this.robot = Objects.requireNonNull(robot, "robot");
    }

    /** @return a straight path from the pose at command start to {@code end}. See {@link DrivePath#lineTo}. */
    public DrivePath lineTo(Pose end) {
        return start().lineTo(end);
    }

    /** @return a Bézier path from the pose at command start to {@code end}. See {@link DrivePath#curveTo}. */
    public DrivePath curveTo(Pose end, Pose control, Pose... moreControls) {
        return start().curveTo(end, control, moreControls);
    }

    /** @return a path in one smooth curve through the given points; see {@link DrivePath#curveThrough}. */
    public DrivePath curveThrough(Pose first, Pose second, Pose... more) {
        return start().curveThrough(first, second, more);
    }

    /**
     * Returns a path builder for red-alliance coordinates. On blue, the builder applies the robot's field
     * symmetry to each waypoint, control point, and facing point as it is added. The starting pose always
     * comes directly from the follower when the command starts.
     */
    public DrivePath.Start fromRed() {
        return start().fromRed();
    }

    /** Returns a path builder that maps blue-alliance coordinates to red on red runs. See {@link #fromRed()}. */
    public DrivePath.Start fromBlue() {
        return start().fromBlue();
    }

    /**
     * Returns a path builder with a speed limit in inches per second for all segments. A segment's own limit
     * takes precedence. The limit applies only to this path and requires Pedro's Foresight algorithm.
     */
    public DrivePath.Start maxSpeed(double inchesPerSecond) {
        return start().maxSpeed(inchesPerSecond);
    }

    /**
     * Holds the current position and turns to field heading {@code headingDegrees} by the shortest
     * route. The command finishes within {@value TurnInPlace#TOLERANCE_DEGREES}° of the target
     * when the angular speed falls below {@value TurnInPlace#STOPPED_DEGREES_PER_SECOND}°/s.
     * It also finishes if the speed stays below that threshold for {@value TurnInPlace#STALL_SECONDS} s
     * outside tolerance. The follower keeps holding the target after completion. Interrupting the
     * command holds the pose reached at interruption.
     */
    public Command turnTo(double headingDegrees) {
        return start().turnTo(headingDegrees);
    }

    // ---------------------------------------------------------------------------------------------
    // Teleop

    /**
     * Returns a manual drive command relative to the driver's station. Positive inputs drive away from the
     * driver, strafe to the driver's left, and turn counterclockwise. {@link TeleOpDrive} reads each input
     * every loop in the range -1 to 1. Field-centric driving requires an accurate heading estimate. Set a
     * start pose or use {@link #resetHeading()} when the robot faces away from the driver.
     */
    public TeleOpDrive fieldCentric(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier counterClockwise) {
        return new TeleOpDrive(this, forward, left, counterClockwise, true, robot.driverHeading());
    }

    /**
     * Returns a manual drive command relative to the robot. Positive inputs drive forward, strafe to the
     * robot's left, and turn counterclockwise. Input ranges match {@link #fieldCentric}.
     */
    public TeleOpDrive robotCentric(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier counterClockwise) {
        return new TeleOpDrive(this, forward, left, counterClockwise, false, 0);
    }

    /**
     * Computes turn power from -1 to 1 toward the field heading {@code headingDegrees}. Positive power turns
     * counterclockwise. Foresight predicts the heading after braking, then applies heading feedback and
     * static feedforward. A teleop can use this as the turn input to {@link #fieldCentric} or
     * {@link #robotCentric}.
     * <pre>{@code
     * () -> gamepad1.rightBumper ? robot.drive.turnPowerTo(90) : -gamepad1.rightStickX
     * }</pre>
     * Returns zero while the follower tracks a path or holds a pose because both operations use the same
     * controllers. The controllers reset after a gap longer than {@value #RESTART_AFTER_SECONDS} seconds
     * between calculations.
     * @throws IllegalStateException if the follower does not use Foresight
     */
    public double turnPowerTo(double headingDegrees) {
        ForesightConfig config = foresight("turnPowerTo").config;
        if (!Double.isFinite(headingDegrees) || follower.following() || follower.holding()) {
            return 0;
        }
        long now = System.nanoTime();
        if (!hasTurnPowerTime || (now - lastTurnPowerNanos) / 1e9 > RESTART_AFTER_SECONDS) {
            config.headingFeedback.get().reset();
            config.headingStaticFF.get().reset();
        }
        lastTurnPowerNanos = now;
        hasTurnPowerTime = true;
        // As Foresight's hold does: correct toward where the heading will settle if braked now.
        double omega = follower.twist().omega;
        Vector2D brake = config.headingBrakeCoefficients.get();
        double settled = follower.pose().heading() + omega * Math.abs(omega) * brake.y() + omega * brake.x();
        double error = Angle.normalizeSigned(Math.toRadians(headingDegrees) - settled);
        double power = config.headingFeedback.get().calculate(0, error)
                + config.headingStaticFF.get().calculate(0, Angle.turnDirection(error));
        if (!Double.isFinite(power)) {
            return 0;
        }
        return Math.max(-1, Math.min(1, power));
    }

    /**
     * Computes turn power toward the X and Y coordinates of {@code point} using {@link #turnPowerTo}.
     * Ignores the point's heading and returns zero at distances under half an inch.
     */
    public double turnPowerToward(Pose point) {
        Objects.requireNonNull(point, "point");
        foresight("turnPowerToward");
        Pose here = Pose.fromPedro(follower.pose());
        double distance = here.distanceTo2D(point);
        return !(distance >= DrivePath.MIN_SEGMENT_INCHES) ? 0 : turnPowerTo(here.angleTo(point));
    }

    /**
     * Sets the follower's heading estimate to the alliance's forward direction, preserving X and Y. For
     * field-centric driving, call this when the robot faces directly away from the driver.
     */
    public void resetHeading() {
        follower.setHeading(Math.toRadians(robot.driverHeading()));
    }

    /**
     * Returns a command that follows a Pedro path with a configured heading rule, such as
     * {@code .linear(..)} or {@code .tangent()}. The command ends when the follower clears its busy flag.
     * Interruption holds the current pose.
     */
    public Command follow(Path path) {
        Objects.requireNonNull(path, "path");
        return Command.build()
                .onStart(() -> follower.follow(path))
                .doneWhen(() -> !follower.isBusy())
                .onEnd(this::holdIfInterrupted)
                .requires(this);
    }

    private DrivePath.Start start() {
        return new DrivePath.Start(this);
    }

    /**
     * @return the follower's Foresight algorithm
     * @throws IllegalStateException if {@code feature} requires Foresight and the follower uses another
     * algorithm
     */
    Foresight foresight(String feature) {
        if (!(follower.algorithm() instanceof Foresight)) {
            throw new IllegalStateException(feature + " needs Pedro's Foresight algorithm, but this follower uses "
                    + follower.algorithm().getClass().getSimpleName() + ".");
        }
        return (Foresight) follower.algorithm();
    }

    UnaryOperator<Pose> fromRedMapping() {
        return robot::fromRed;
    }

    UnaryOperator<Pose> fromBlueMapping() {
        return robot::fromBlue;
    }

    Set<Object> requirement() {
        return Collections.singleton(this);
    }

    void holdIfInterrupted(boolean interrupted) {
        if (interrupted) {
            follower.hold(follower.pose());
        }
    }
}
