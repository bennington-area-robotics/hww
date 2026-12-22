package dev.cjomaa.hww.drive;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.util.RobotLog;
import dev.cjomaa.hww.utilities.Pose;

import java.util.function.LongSupplier;

/**
 * Tracks turn completion from heading error and angular speed while Pedro holds a pose. Foresight can clear
 * its busy flag after 100 ms even while the robot is turning. Completion leaves the follower holding the
 * target.
 */
final class TurnInPlace {
    /** Maximum heading error for a stopped turn to finish without waiting for the stall timeout. */
    static final double TOLERANCE_DEGREES = 2;
    /** Angular speed threshold in degrees per second below which the robot counts as stopped. */
    static final double STOPPED_DEGREES_PER_SECOND = 10;
    /** Seconds below the stopped-speed threshold before a turn outside tolerance finishes. */
    static final double STALL_SECONDS = 0.5;

    private final Follower follower;
    private final LongSupplier clock;
    private Pose target;
    private long lastTurningNanos;

    TurnInPlace(Follower follower) {
        this(follower, System::nanoTime);
    }

    TurnInPlace(Follower follower, LongSupplier clock) {
        this.follower = follower;
        this.clock = clock;
    }

    void start(Pose target) {
        this.target = target;
        lastTurningNanos = clock.getAsLong();
        follower.algorithm().reset();   // so follower.isBusy() reads true for anything watching it
        follower.hold(target.toPedro());
    }

    boolean isDone() {
        if (!follower.holding()) {
            return true;    // something else has taken the follower over
        }
        long now = clock.getAsLong();
        double omega = follower.twist().omega;
        boolean stopped = !Double.isFinite(omega) || Math.abs(Math.toDegrees(omega)) < STOPPED_DEGREES_PER_SECOND;
        if (!stopped) {
            lastTurningNanos = now;
            return false;
        }
        double error = Math.abs(Pose.fromPedro(follower.pose()).headingDifferenceTo(target));
        if (Double.isFinite(error) && error <= TOLERANCE_DEGREES) {
            return true;
        }
        if ((now - lastTurningNanos) / 1e9 >= STALL_SECONDS) {
            RobotLog.ww("HWW", "TurnInPlace timed out stalled %.1f deg from target %.1f deg",
                    error, target.heading());
            return true;
        }
        return false;
    }
}
