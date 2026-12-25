package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import dev.cjomaa.hww.commands.Command;
import dev.cjomaa.hww.core.*;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import dev.cjomaa.hww.hardware.PositionControl;
import dev.cjomaa.hww.hardware.SmartServo;
import dev.cjomaa.hww.hardware.Travel;
import dev.cjomaa.hww.hardware.controllers.PID;
import dev.cjomaa.hww.hardware.gobilda.GoBilda;
import dev.cjomaa.hww.utilities.FieldSymmetry;
import dev.cjomaa.hww.utilities.Pose;

import static dev.cjomaa.hww.commands.Commands.*;

public class MyRobot extends PedroRobot {
    private final PositionControl lift;
    private final SmartServo claw;
    private static final MatchStateConfig<MyRobot> MATCH = MatchStateConfig.builder(MyRobot.class)
            .pose()
            .position("Lift", r -> r.lift)
            .build();

    public MyRobot(RobotContext context) {
        super(context, Constants::create);
        claw = hardware().controlHub().servo(2);
        lift = hardware().expansionHub().motor(0).positionControl()
                .unitsPerTick(GoBilda.yellowJacket(312)
                        .spool(1.5, DistanceUnit.INCH).inchesPerTick())
                .controller(PID.builder().kP(0.12).build())
                .travel(Travel.clamped(0, 30))
                .tolerance(0.25)
                .build();
        // Start fully lowered unless teleop restores the last measured height.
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

    public abstract static class Auto extends RobotAuto<MyRobot> {
        @Override protected MyRobot createRobot(RobotContext context) { return new MyRobot(context); }
        @Override protected MatchStateConfig<MyRobot> matchStateConfig() { return MATCH; }
        @Override protected Pose startPose() { return robot.fromRed(new Pose(-60, 12, 0)); }

        @Override protected Command routine() {
            return sequence(
                    robot.grip(true),
                    waitSeconds(0.3),
                    robot.drive.fromRed().lineTo(new Pose(-24, 24, 45)),
                    robot.score(),
                    robot.drive.fromRed().lineTo(new Pose(-12, 48, 90)));
        }
    }

    public abstract static class Driver extends RobotTeleOp<MyRobot> {
        @Override protected MyRobot createRobot(RobotContext context) { return new MyRobot(context); }
        @Override protected MatchStateConfig<MyRobot> matchStateConfig() { return MATCH; }
        @Override protected Pose startPose() { return new Pose(0, 0, robot.driverHeading()); }

        @Override protected void onInitialize() {
            showDiagnostics();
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

    @Autonomous(name = "Red Auto")
    public static class RedAuto extends Auto implements RedAlliance {}
    @Autonomous(name = "Blue Auto")
    public static class BlueAuto extends Auto implements BlueAlliance {}
    @TeleOp(name = "Red Drive")
    public static class RedDrive extends Driver implements RedAlliance {}
    @TeleOp(name = "Blue Drive")
    public static class BlueDrive extends Driver implements BlueAlliance {}
}
