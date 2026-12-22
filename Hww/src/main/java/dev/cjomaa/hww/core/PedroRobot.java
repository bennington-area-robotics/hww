package dev.cjomaa.hww.core;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;
import dev.cjomaa.hww.drive.PedroDrive;
import dev.cjomaa.hww.utilities.Pose;

import java.util.Objects;
import java.util.function.Function;

/**
 * A {@link Robot} that uses Pedro Pathing 3 for localization and driving. The constructor creates the
 * follower with the supplied factory. HWW updates the follower in every init and active loop, before
 * {@link #update()} runs in active loops.
 * <pre>{@code
 * public class MyRobot extends PedroRobot {
 *     public MyRobot(RobotContext context) {
 *         super(context, Constants::create);
 *         ...
 *     }
 * }
 *
 * // in an auto's routine():
 * return sequence(
 *         robot.drive.fromRed().lineTo(SCORING),
 *         robot.lift.moveTo(28),
 *         robot.drive.fromRed().lineTo(BACK_OFF).curveTo(PARK, AROUND_THE_POLE));
 * }</pre>
 * {@link #getPose()} and {@link #setPose} convert between HWW and Pedro poses. Autonomous start poses and
 * restored teleop poses use the same follower.
 */
public abstract class PedroRobot extends Robot {
    /** Drive commands and the underlying Pedro follower. */
    public final PedroDrive drive;

    /**
     * @param createFollower builds the follower from the hardware map, usually
     *                       {@code Constants::create}
     */
    protected PedroRobot(RobotContext context, Function<HardwareMap, Follower> createFollower) {
        super(context);
        Follower follower = Objects.requireNonNull(createFollower.apply(hardwareMap()),
                getClass().getSimpleName() + ": the follower factory returned null");
        drive = new PedroDrive(follower, this);
    }

    @Override
    void frameworkUpdate(boolean started) {
        drive.follower.update();
        super.frameworkUpdate(started);
    }

    @Override
    void frameworkStop() {
        drive.follower.stop();
    }

    /** @return the follower's pose. */
    @Override
    public Pose getPose() {
        return Pose.fromPedro(drive.follower.pose());
    }

    /** Sets the follower's pose estimate from an HWW pose in inches and degrees. */
    @Override
    public void setPose(Pose pose) {
        drive.follower.setPose(pose.toPedro());
    }
}
