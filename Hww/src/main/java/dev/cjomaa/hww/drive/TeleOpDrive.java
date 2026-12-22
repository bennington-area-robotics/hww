package dev.cjomaa.hww.drive;

import dev.cjomaa.hww.commands.Command;

import java.util.Objects;
import java.util.Set;
import java.util.function.DoubleSupplier;

/**
 * Manual drive command that reads forward, left, and counterclockwise inputs from -1 to 1 each loop. The
 * teleop supplies the stick mappings, deadbands, and speed scaling. Both driving modes use the same input
 * signs.
 * <pre>{@code
 * setDefault(robot.drive.fieldCentric(
 *         () -> -gamepad1.leftStickY,      // forward; the SDK reads stick-up as negative
 *         () -> -gamepad1.leftStickX,      // left
 *         () -> -gamepad1.rightStickX));   // counter-clockwise
 * }</pre>
 * The command runs until interrupted, then stops the follower. As a default command, it restarts when a path
 * or turn releases the drive.
 */
public final class TeleOpDrive implements Command {
    private final PedroDrive drive;
    private final DoubleSupplier forward, left, counterClockwise;
    private final boolean fieldCentric;
    private final double driverHeadingRadians;

    TeleOpDrive(PedroDrive drive, DoubleSupplier forward, DoubleSupplier left, DoubleSupplier counterClockwise,
                boolean fieldCentric, double driverHeadingDegrees) {
        this.drive = drive;
        this.forward = Objects.requireNonNull(forward, "forward");
        this.left = Objects.requireNonNull(left, "left");
        this.counterClockwise = Objects.requireNonNull(counterClockwise, "counterClockwise");
        this.fieldCentric = fieldCentric;
        this.driverHeadingRadians = Math.toRadians(driverHeadingDegrees);
    }

    @Override
    public void start() {
        // Release any pose hold left by a finished path or turn so turnPowerTo() works on the first loop.
        if (drive.follower.holding()) {
            drive.follower.stop();
        }
    }

    @Override
    public void update() {
        double forward = this.forward.getAsDouble();
        double left = this.left.getAsDouble();
        if (fieldCentric) {
            // Forward and left are the driver's; turn them into the robot's.
            double angle = driverHeadingRadians - drive.follower.pose().heading();
            double cos = Math.cos(angle), sin = Math.sin(angle);
            double robotForward = forward * cos - left * sin;
            left = forward * sin + left * cos;
            forward = robotForward;
        }
        drive.follower.manual(forward, left,
                counterClockwise.getAsDouble());   // Pedro: forward, left, counter-clockwise
    }

    @Override
    public boolean isDone() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        drive.follower.stop();
    }

    @Override
    public Set<Object> requirements() {
        return drive.requirement();
    }
}
