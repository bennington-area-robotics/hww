package org.firstinspires.ftc.teamcode.examples;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import dev.cjomaa.hww.commands.Command;
import dev.cjomaa.hww.core.Alliance;
import dev.cjomaa.hww.core.Field;
import dev.cjomaa.hww.core.Hww;
import dev.cjomaa.hww.core.MatchHandoff;
import dev.cjomaa.hww.drive.PedroDrive;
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
 * Compilable competition robot example for Option B (Composition Over Inheritance).
 */
public class OptionBCompetitionRobot {
    public final Field field;
    public final PedroDrive drive;
    public final PositionControl lift;
    public final SmartServo claw;

    public OptionBCompetitionRobot(Hww hww, Alliance alliance) {
        field = new Field(alliance, FieldSymmetry.MIRROR_Y, 90);
        drive = new PedroDrive(hww, Constants.create(hww.hardware.getHardwareMap()), field);
        claw = hww.hardware.controlHub().servo(2);
        lift = hww.hardware.expansionHub().motor(0).positionControl()
                .unitsPerTick(GoBilda.yellowJacket(312)
                        .spool(1.5, DistanceUnit.INCH).inchesPerTick())
                .controller(PID.builder().kP(0.12).build())
                .travel(Travel.clamped(0, 30))
                .tolerance(0.25)
                .build();
        lift.resetPosition(0);

        hww.display.show("Alliance", field::alliance);
        hww.display.show("Height", lift::getPosition, "in");
        hww.display.show("Pose", drive::getPose);
    }

    public Command grip(boolean closed) {
        return run(() -> claw.setPosition(closed ? 0.7 : 0.2)).requires(claw);
    }

    public Command score() {
        return sequence(lift.moveTo(28), grip(false), waitSeconds(0.3), lift.moveTo(0));
    }

    static void runAuto(LinearOpMode opMode, Alliance alliance) {
        try (Hww hww = new Hww(opMode)) {
            OptionBCompetitionRobot robot = new OptionBCompetitionRobot(hww, alliance);
            robot.drive.setPose(robot.field.fromRed(new Pose(-60, 12, 0)));

            while (opMode.opModeInInit()) {
                hww.beginLoop();
                hww.endInitLoop();
            }
            if (opMode.isStopRequested()) return;

            hww.schedule(sequence(
                    robot.grip(true),
                    waitSeconds(0.3),
                    robot.drive.fromRed().lineTo(new Pose(-24, 24, 45)),
                    robot.score(),
                    robot.drive.fromRed().lineTo(new Pose(-12, 48, 90))));

            while (opMode.opModeIsActive()) {
                hww.beginLoop();
                MatchHandoff.savePose(alliance, robot.drive.getPose());
                MatchHandoff.save("lift", robot.lift.getPosition());
                hww.endLoop();
            }
        }
    }

    static void runTeleOp(LinearOpMode opMode, Alliance alliance) {
        try (Hww hww = new Hww(opMode)) {
            OptionBCompetitionRobot robot = new OptionBCompetitionRobot(hww, alliance);
            Pose handedOff = MatchHandoff.takePose(alliance);
            if (handedOff != null) {
                robot.drive.setPose(handedOff);
                Double liftHeight = MatchHandoff.take("lift");
                if (liftHeight != null) robot.lift.resetPosition(liftHeight);
            } else {
                robot.drive.setPose(new Pose(0, 0, robot.field.driverHeading()));
            }

            hww.setDefault(robot.drive.fieldCentric(
                    () -> -hww.gamepad1.leftStickY,
                    () -> -hww.gamepad1.leftStickX,
                    () -> -hww.gamepad1.rightStickX));

            while (opMode.opModeInInit()) {
                hww.beginLoop();
                if (hww.gamepad1.optionPressed()) robot.drive.resetHeading();
                hww.endInitLoop();
            }
            if (opMode.isStopRequested()) return;

            while (opMode.opModeIsActive()) {
                hww.beginLoop();
                if (hww.gamepad2.aPressed()) hww.schedule(robot.grip(true));
                if (hww.gamepad2.bPressed()) hww.schedule(robot.grip(false));
                if (hww.gamepad2.yPressed()) hww.schedule(robot.score());
                if (hww.gamepad2.dpadDownPressed()) hww.schedule(robot.lift.moveTo(0));
                hww.endLoop();
            }
        }
    }

    @Disabled @Autonomous(name = "Example: Option B Red Auto")
    public static class RedAuto extends LinearOpMode {
        @Override public void runOpMode() { runAuto(this, Alliance.RED); }
    }

    @Disabled @Autonomous(name = "Example: Option B Blue Auto")
    public static class BlueAuto extends LinearOpMode {
        @Override public void runOpMode() { runAuto(this, Alliance.BLUE); }
    }

    @Disabled @TeleOp(name = "Example: Option B Red Drive")
    public static class RedDrive extends LinearOpMode {
        @Override public void runOpMode() { runTeleOp(this, Alliance.RED); }
    }

    @Disabled @TeleOp(name = "Example: Option B Blue Drive")
    public static class BlueDrive extends LinearOpMode {
        @Override public void runOpMode() { runTeleOp(this, Alliance.BLUE); }
    }
}
