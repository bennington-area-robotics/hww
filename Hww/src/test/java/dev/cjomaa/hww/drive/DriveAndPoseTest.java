package dev.cjomaa.hww.drive;

import com.pedropathing.follower.Follower;
import dev.cjomaa.hww.core.Robot;
import dev.cjomaa.hww.utilities.FieldSymmetry;
import dev.cjomaa.hww.utilities.Pose;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

class DriveAndPoseTest {
    @Test
    void poseNormalizesNegativeZeroForEqualsHashCodeAndAngleTo() {
        Pose original = new Pose(0.0, 10.0, 90.0);
        Pose mirrored = FieldSymmetry.MIRROR_X.apply(original);

        assertEquals(original, mirrored);
        assertEquals(original.hashCode(), mirrored.hashCode());
        assertEquals("(x=0.0, y=10.0, heading=90.0)", mirrored.toString());
        assertEquals(0.0, original.angleTo(mirrored), 1e-9);
        assertEquals(0.0, new Pose(-0.0, -0.0, -0.0).angleTo(new Pose(0.0, 0.0, 0.0)), 1e-9);
    }

    @Test
    void poseConversionsRejectNullInputs() {
        assertThrows(NullPointerException.class, () -> Pose.from((org.firstinspires.ftc.robotcore.external.navigation.Pose2D) null));
        assertThrows(NullPointerException.class, () -> Pose.from((org.firstinspires.ftc.robotcore.external.navigation.Pose3D) null));
        assertThrows(NullPointerException.class, () -> Pose.fromPedro(null));
    }

    @Test
    void teleOpDriveStartReleasesFollowerHold() {
        Follower follower = mock(Follower.class);
        Robot robot = mock(Robot.class);
        when(follower.holding()).thenReturn(true);

        PedroDrive drive = new PedroDrive(follower, robot);
        TeleOpDrive teleOpDrive = drive.robotCentric(() -> 0, () -> 0, () -> 0);

        teleOpDrive.start();
        verify(follower).stop();
    }

    @Test
    void drivePathRejectsFacingOwnEndpointAndNonFiniteTurnTo() {
        Follower follower = mock(Follower.class);
        Robot robot = mock(Robot.class);
        PedroDrive drive = new PedroDrive(follower, robot);

        Pose target = new Pose(20, 10, 0);
        assertThrows(IllegalArgumentException.class, () -> drive.lineTo(target).facing(target));
        assertThrows(IllegalArgumentException.class, () -> drive.turnTo(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> drive.turnTo(Double.POSITIVE_INFINITY));
    }

    @Test
    void turnInPlaceFinishesWhenFollowerNoLongerHolding() {
        Follower follower = mock(Follower.class);
        when(follower.holding()).thenReturn(false);

        TurnInPlace turn = new TurnInPlace(follower, () -> 0L);
        assertTrue(turn.isDone());
    }
}
