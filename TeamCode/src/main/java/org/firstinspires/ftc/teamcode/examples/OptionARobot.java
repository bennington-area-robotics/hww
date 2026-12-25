package org.firstinspires.ftc.teamcode.examples;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import dev.cjomaa.hww.commands.Command;
import dev.cjomaa.hww.core.*;
import dev.cjomaa.hww.hardware.PositionControl;
import dev.cjomaa.hww.hardware.SmartServo;
import dev.cjomaa.hww.hardware.Travel;
import dev.cjomaa.hww.hardware.controllers.PID;
import dev.cjomaa.hww.hardware.gobilda.GoBilda;
import dev.cjomaa.hww.utilities.FieldSymmetry;
import dev.cjomaa.hww.utilities.Pose;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static dev.cjomaa.hww.commands.Commands.*;

/**
 * Compilable example for Option A ("Slim & Stabilize"): keeps HWW's framework UX
 * while replacing SDK-internal Hub/ConfiguredPorts parsing and HandoffDelivery with
 * standard named lookups and a 70-line {@link MatchHandoff}.
 */
public class OptionARobot extends PedroRobot {
    private final PositionControl lift;
    private final SmartServo claw;

    public OptionARobot(RobotContext context) {
        super(context, Constants::create);
        claw = hardware().servo("claw");
        lift = hardware().motor("lift").positionControl()
                .unitsPerTick(GoBilda.yellowJacket(312)
                        .spool(1.5, DistanceUnit.INCH).inchesPerTick())
                .controller(PID.builder().kP(0.12).build())
                .travel(Travel.clamped(0, 30))
                .tolerance(0.25)
                .build();
        lift.resetPosition(0);
        display().show("Height", lift::getPosition, "in");
        display().show("Pose", this::getPose);
    }

    @Override protected FieldSymmetry fieldSymmetry() { return FieldSymmetry.MIRROR_Y; }
    @Override protected double redDriverHeading() { return 90; }

    private Command grip(boolean closed) {
        return run(() -> claw.setPosition(closed ? 0.7 : 0.2)).requires(claw);
    }

    private Command score() {
        return sequence(lift.moveTo(28), grip(false), waitSeconds(0.3), lift.moveTo(0));
    }

    public abstract static class Auto extends RobotAuto<OptionARobot> {
        @Override protected Pose startPose() { return robot.fromRed(new Pose(-60, 12, 0)); }

        @Override protected Command routine() {
            return sequence(
                    robot.grip(true),
                    waitSeconds(0.3),
                    robot.drive.fromRed().lineTo(new Pose(-24, 24, 45)),
                    robot.score(),
                    robot.drive.fromRed().lineTo(new Pose(-12, 48, 90)));
        }

        @Override protected void onTick() {
            MatchHandoff.savePose(getAlliance(), robot.getPose());
            MatchHandoff.save("lift", robot.lift.getPosition());
        }
    }

    public abstract static class Driver extends RobotTeleOp<OptionARobot> {
        @Override protected Pose startPose() { return new Pose(0, 0, robot.driverHeading()); }

        @Override protected void onInitialize() {
            Pose handedOff = MatchHandoff.takePose(getAlliance());
            if (handedOff != null) {
                robot.setPose(handedOff);
                Double liftHeight = MatchHandoff.take("lift");
                if (liftHeight != null) robot.lift.resetPosition(liftHeight);
            }
            setDefault(robot.drive.fieldCentric(
                    () -> -gamepad1.leftStickY,
                    () -> -gamepad1.leftStickX,
                    () -> -gamepad1.rightStickX));
        }

        @Override protected void onInitLoop() {
            if (gamepad1.optionPressed()) robot.drive.resetHeading();
        }

        @Override protected void onTick() {
            if (gamepad2.aPressed()) schedule(robot.grip(true));
            if (gamepad2.bPressed()) schedule(robot.grip(false));
            if (gamepad2.yPressed()) schedule(robot.score());
            if (gamepad2.dpadDownPressed()) schedule(robot.lift.moveTo(0));
        }
    }

    @Disabled @Autonomous(name = "Example: Option A Red Auto")
    public static class RedAuto extends Auto implements RedAlliance {}
    @Disabled @Autonomous(name = "Example: Option A Blue Auto")
    public static class BlueAuto extends Auto implements BlueAlliance {}
    @Disabled @TeleOp(name = "Example: Option A Red Drive")
    public static class RedDrive extends Driver implements RedAlliance {}
    @Disabled @TeleOp(name = "Example: Option A Blue Drive")
    public static class BlueDrive extends Driver implements BlueAlliance {}
}
