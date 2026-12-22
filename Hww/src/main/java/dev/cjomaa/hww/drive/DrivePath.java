package dev.cjomaa.hww.drive;

import com.pedropathing.api.Paths;
import com.pedropathing.config.Modifier;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.paths.curves.Line;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import dev.cjomaa.hww.commands.Command;
import dev.cjomaa.hww.utilities.Pose;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.function.UnaryOperator;

/**
 * A sequence of line and curve segments that runs as one drive command. Each segment ends at a {@link Pose}
 * in inches and degrees.
 * <pre>{@code
 * robot.drive.fromRed()
 *         .lineTo(PICKUP).backwards()
 *         .curveTo(SCORE, CONTROL).tangent()
 *         .lineTo(PARK).facing(GOAL).maxSpeed(30)
 * }</pre>
 * The command requires {@code robot.drive}. Each run builds a Pedro path from the follower's current pose.
 * Later segments start at the preceding waypoint.
 * <ul>
 * <li><b>Heading.</b> Each segment interpolates along the shortest turn to its endpoint heading.
 * {@link #tangent()}, {@link #backwards()}, {@link #keepHeading()}, and {@link #facing(Pose)} replace that
 * heading for the preceding segment. {@link #turnWithin(double)} changes when the turn finishes.</li>
 * <li><b>Waypoints.</b> With Pedro's default path skipping, the follower continues through intermediate
 * waypoints without braking for a stop. To stop at a waypoint, split the motion into separate path
 * commands.</li>
 * <li><b>Speed.</b> {@code robot.drive.maxSpeed(30)} limits the whole path. {@link #maxSpeed(double)} after
 * a segment overrides that limit for the segment.</li>
 * <li><b>Completion.</b> The command ends when {@code follower.isBusy()} returns false. Interruption holds
 * the current pose.</li>
 * <li><b>Short segments.</b> The command skips leading segments shorter than half an inch. If all segments
 * are skipped, the follower holds the final waypoint and uses the completion criteria of
 * {@link PedroDrive#turnTo}.</li>
 * </ul>
 * The builder rejects later segments shorter than half an inch, duplicate heading or speed settings on a
 * segment, and changes after the first run starts.
 */
public final class DrivePath implements Command {
    /**
     * Minimum segment length in inches. Shorter leading segments are skipped at start.
     */
    static final double MIN_SEGMENT_INCHES = 0.5;

    private final PedroDrive drive;
    private final UnaryOperator<Pose> toField;
    private final Modifier pathSpeed;
    private final List<Segment> segments = new ArrayList<>();
    private final TurnInPlace turn;
    private boolean started;
    private boolean turning;   // this run is a turn in place: the robot was already at every waypoint

    private DrivePath(Start start) {
        this.drive = start.drive;
        this.toField = start.toField;
        this.pathSpeed = start.speed;
        this.turn = new TurnInPlace(drive.follower);
    }

    // ---------------------------------------------------------------------------------------------
    // Segments

    /** Adds a straight line to {@code end}. */
    public DrivePath lineTo(Pose end) {
        return add(Kind.LINE, "lineTo", end);
    }

    /**
     * Adds a Bézier curve to {@code end}. Control points shape the curve in the order supplied. The curve
     * need not pass through them, and their headings are ignored.
     */
    public DrivePath curveTo(Pose end, Pose control, Pose... moreControls) {
        return add(Kind.CURVE, "curveTo", end, prepend(control, moreControls));
    }

    /**
     * Adds one Bézier curve through all supplied points in order. The last point defines the endpoint and
     * heading. With many points, the curve can deviate substantially between them.
     */
    public DrivePath curveThrough(Pose first, Pose second, Pose... more) {
        Pose[] all = prepend(first, prepend(second, more));
        return add(Kind.THROUGH, "curveThrough", all[all.length - 1], Arrays.copyOf(all, all.length - 1));
    }

    // ---------------------------------------------------------------------------------------------
    // Heading rules and speed, for the segment just added

    /** Aligns the robot's heading with the direction of travel along the last segment. */
    public DrivePath tangent() {
        return setHeading(HeadingRule.TANGENT, 1, null, "tangent()");
    }

    /** Faces the robot opposite the direction of travel along the last segment. */
    public DrivePath backwards() {
        return setHeading(HeadingRule.BACKWARDS, 1, null, "backwards()");
    }

    /** The last segment keeps the heading it starts with. */
    public DrivePath keepHeading() {
        return setHeading(HeadingRule.KEEP, 1, null, "keepHeading()");
    }

    /** The last segment keeps the robot facing {@code point} (its heading is ignored), mapped like the waypoints. */
    public DrivePath facing(Pose point) {
        checkNotStarted();
        Objects.requireNonNull(point, "point");
        Pose mapped = toField.apply(point);
        Segment last = segments.get(segments.size() - 1);
        if (!(last.end.distanceTo2D(mapped) >= MIN_SEGMENT_INCHES)) {
            throw new IllegalArgumentException(
                    last + " can't face a point within " + MIN_SEGMENT_INCHES + " in of its own endpoint.");
        }
        return setHeading(HeadingRule.FACING, 1, mapped, "facing" + point);
    }

    /**
     * Completes the last segment's turn by {@code fraction} of its length, then holds the endpoint heading.
     * For example, {@code 0.3} completes the turn in the first 30%.
     */
    public DrivePath turnWithin(double fraction) {
        if (!(fraction > 0 && fraction <= 1)) {
            throw new IllegalArgumentException(
                    "turnWithin takes a fraction of the segment, above 0 and at most 1, not " + fraction);
        }
        return setHeading(HeadingRule.TURN, fraction, null, "turnWithin(" + fraction + ")");
    }

    /**
     * Sets the last segment's maximum speed in inches per second. Requires Pedro's Foresight algorithm.
     */
    public DrivePath maxSpeed(double inchesPerSecond) {
        checkNotStarted();
        Segment last = segments.get(segments.size() - 1);
        if (last.speed != null) {
            throw new IllegalStateException(last + " already has a maxSpeed; give each segment one.");
        }
        last.speed = speedLimit(drive, inchesPerSecond);
        return this;
    }

    // ---------------------------------------------------------------------------------------------
    // Command

    @Override
    public void start() {
        started = true;
        Follower follower = drive.follower;
        com.pedropathing.math.Pose here = follower.pose();
        Pose from = Pose.fromPedro(here);
        double heading = here.heading();    // radians: where the next segment starts turning from
        List<Path> paths = new ArrayList<>();
        for (Segment segment : segments) {
            Curve curve = segment.curveFrom(from);
            if (curve == null) {
                // Only a leading segment can be this short (later ones are checked as they're
                // written), so the robot is already there: skip it, keeping its target heading for the next segment.
                heading = segment.holdPose(from).toPedro().heading();
                continue;
            }
            Path path = segment.withHeading(Paths.path(curve), heading);
            List<Modifier> modifiers = new ArrayList<>();
            if (pathSpeed != null) {
                modifiers.add(pathSpeed);
            }
            if (segment.speed != null) {
                modifiers.add(segment.speed);   // applied after the path's, so it wins
            }
            if (!modifiers.isEmpty()) {
                path = path.with(modifiers);
            }
            paths.add(path);
            heading = path.endPose().heading();
            from = segment.end;
        }
        turning = paths.isEmpty();
        if (turning) {
            turn.start(segments.get(segments.size() - 1).holdPose(Pose.fromPedro(here)));
        } else {
            follower.follow(paths.size() == 1 ? paths.get(0) : Paths.path(paths.toArray(new Path[0])));
        }
    }

    @Override
    public boolean isDone() {
        return turning ? turn.isDone() : !drive.follower.isBusy();
    }

    @Override
    public void end(boolean interrupted) {
        drive.holdIfInterrupted(interrupted);
    }

    @Override
    public Set<Object> requirements() {
        return drive.requirement();
    }

    @Override
    public String toString() {
        StringBuilder text = new StringBuilder("DrivePath[");
        for (int i = 0; i < segments.size(); i++) {
            text.append(i == 0 ? "" : ", ").append(segments.get(i).written);
        }
        return text.append(']').toString();
    }

    // ---------------------------------------------------------------------------------------------

    private DrivePath add(Kind kind, String method, Pose end, Pose... via) {
        checkNotStarted();
        Objects.requireNonNull(end, method + ": end");
        Pose[] mappedVia = new Pose[via.length];
        for (int i = 0; i < via.length; i++) {
            mappedVia[i] = toField.apply(Objects.requireNonNull(via[i], method + ": point"));
        }
        Segment segment = new Segment(segments.size() + 1, method + end, kind, toField.apply(end), mappedVia);
        if (!segments.isEmpty() && segment.curveFrom(segments.get(segments.size() - 1).end) == null) {
            throw new IllegalArgumentException(segment + " goes nowhere: from the waypoint before it, it's under "
                    + MIN_SEGMENT_INCHES + " in long. Leave it out, or end the path there and start another.");
        }
        segments.add(segment);
        return this;
    }

    private DrivePath setHeading(HeadingRule rule, double turnFraction, Pose facing, String written) {
        checkNotStarted();
        Segment last = segments.get(segments.size() - 1);
        if (last.headingRuleWritten != null) {
            throw new IllegalStateException(last + " already has a heading rule, " + last.headingRuleWritten
                    + ", so it can't also take " + written + ".");
        }
        last.headingRule = rule;
        last.turnFraction = turnFraction;
        last.facing = facing;
        last.headingRuleWritten = written;
        return this;
    }

    private void checkNotStarted() {
        if (started) {
            throw new IllegalStateException(this + " has already started; finish writing a path before running it.");
        }
    }

    private static Modifier speedLimit(PedroDrive drive, double inchesPerSecond) {
        if (!(inchesPerSecond > 0) || Double.isInfinite(inchesPerSecond)) {
            throw new IllegalArgumentException(
                    "maxSpeed takes a speed in inches per second above 0, not " + inchesPerSecond);
        }
        return drive.foresight("maxSpeed").config.maxVelocityConstraint.at(inchesPerSecond);
    }

    private static Pose[] prepend(Pose first, Pose[] rest) {
        Pose[] all = new Pose[rest.length + 1];
        all[0] = first;
        System.arraycopy(rest, 0, all, 1, rest.length);
        return all;
    }

    private enum Kind { LINE, CURVE, THROUGH }

    private enum HeadingRule { TURN, TANGENT, BACKWARDS, KEEP, FACING }

    private static final class Segment {
        final int number;
        final String written;
        final Kind kind;
        final Pose end;         // on this run's field
        final Pose[] via;       // control points, or points passed through, on this run's field
        HeadingRule headingRule = HeadingRule.TURN;
        double turnFraction = 1;
        Pose facing;
        String headingRuleWritten;
        Modifier speed;

        Segment(int number, String written, Kind kind, Pose end, Pose[] via) {
            this.number = number;
            this.written = written;
            this.kind = kind;
            this.end = end;
            this.via = via;
        }

        /** @return this segment's curve from {@code start}, or null if it's shorter than {@link #MIN_SEGMENT_INCHES}. */
        Curve curveFrom(Pose start) {
            if (kind == Kind.LINE) {
                return !(start.distanceTo2D(end) >= MIN_SEGMENT_INCHES) ? null
                        : new Line(start.toPedro(), end.toPedro());
            }
            com.pedropathing.math.Pose[] points = new com.pedropathing.math.Pose[via.length + 2];
            points[0] = start.toPedro();
            for (int i = 0; i < via.length; i++) {
                points[i + 1] = via[i].toPedro();
            }
            points[points.length - 1] = end.toPedro();
            Curve curve = kind == Kind.CURVE ? new BezierCurve(points) : BezierCurve.through(points);
            return !(curve.length() >= MIN_SEGMENT_INCHES) ? null : curve;
        }

        /** @param startHeading radians, the heading this segment starts from */
        Path withHeading(Path path, double startHeading) {
            switch (headingRule) {
                case TANGENT:
                    return path.tangent();
                case BACKWARDS:
                    return path.reverseTangent();
                case KEEP:
                    return path.constant(startHeading);
                case FACING:
                    return path.facingPoint(facing.toPedro());
                default:
                    return path.linear(startHeading, end.toPedro().heading(), turnFraction);
            }
        }

        /** Where to hold when the robot, at {@code here}, is already at this waypoint. */
        Pose holdPose(Pose here) {
            double heading;
            switch (headingRule) {
                case TURN:
                    heading = end.heading();
                    break;
                case FACING:
                    heading = end.distanceTo2D(facing) < MIN_SEGMENT_INCHES ? here.heading() : end.angleTo(facing);
                    break;
                default:
                    heading = here.heading();   // no direction of travel to face along
            }
            return new Pose(end.x(), end.y(), heading);
        }

        @Override
        public String toString() {
            return "Segment " + number + " (" + written + ")";
        }
    }

    /**
     * Configures alliance mapping and a path-wide speed limit before the first segment. Each option can be
     * set once, in either order.
     */
    public static final class Start {
        private final PedroDrive drive;
        private UnaryOperator<Pose> toField = UnaryOperator.identity();
        private String mapping;
        private Modifier speed;

        Start(PedroDrive drive) {
            this.drive = drive;
        }

        /** The path's poses are written for the red alliance; see {@link PedroDrive#fromRed()}. */
        public Start fromRed() {
            return map(drive.fromRedMapping(), "fromRed()");
        }

        /** The path's poses are written for the blue alliance; see {@link PedroDrive#fromRed()}. */
        public Start fromBlue() {
            return map(drive.fromBlueMapping(), "fromBlue()");
        }

        /** The whole path drives no faster than {@code inchesPerSecond}; see {@link PedroDrive#maxSpeed}. */
        public Start maxSpeed(double inchesPerSecond) {
            if (speed != null) {
                throw new IllegalStateException("This path already has a maxSpeed; give it one.");
            }
            speed = speedLimit(drive, inchesPerSecond);
            return this;
        }

        /** See {@link DrivePath#lineTo}. */
        public DrivePath lineTo(Pose end) {
            return new DrivePath(this).lineTo(end);
        }

        /** See {@link DrivePath#curveTo}. */
        public DrivePath curveTo(Pose end, Pose control, Pose... moreControls) {
            return new DrivePath(this).curveTo(end, control, moreControls);
        }

        /** See {@link DrivePath#curveThrough}. */
        public DrivePath curveThrough(Pose first, Pose second, Pose... more) {
            return new DrivePath(this).curveThrough(first, second, more);
        }

        /**
         * Turns in place to {@code headingDegrees}, mapped like a waypoint's heading; see
         * {@link PedroDrive#turnTo}. Throws after {@code maxSpeed}, which doesn't limit turning.
         */
        public Command turnTo(double headingDegrees) {
            if (!Double.isFinite(headingDegrees)) {
                throw new IllegalArgumentException("headingDegrees must be finite, not " + headingDegrees);
            }
            if (speed != null) {
                throw new IllegalStateException(
                        "maxSpeed limits driving along a path, not turning in place, so it can't go with turnTo.");
            }
            double heading = toField.apply(new Pose(0, 0, headingDegrees)).heading();
            TurnInPlace turn = new TurnInPlace(drive.follower);
            return Command.build()
                    .onStart(() -> {
                        Pose here = Pose.fromPedro(drive.follower.pose());
                        turn.start(new Pose(here.x(), here.y(), heading));
                    })
                    .doneWhen(turn::isDone)
                    .onEnd(drive::holdIfInterrupted)
                    .requires(drive);
        }

        private Start map(UnaryOperator<Pose> mapping, String written) {
            if (this.mapping != null) {
                throw new IllegalStateException(
                        "This path is already " + this.mapping + ", so it can't also be " + written + ".");
            }
            this.mapping = written;
            this.toField = mapping;
            return this;
        }
    }
}
