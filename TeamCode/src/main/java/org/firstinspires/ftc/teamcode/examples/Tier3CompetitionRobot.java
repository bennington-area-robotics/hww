package org.firstinspires.ftc.teamcode.examples;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import dev.cjomaa.hww.commands.Command;
import dev.cjomaa.hww.commands.Scheduler;
import dev.cjomaa.hww.core.Alliance;
import dev.cjomaa.hww.core.Display;
import dev.cjomaa.hww.core.Field;
import dev.cjomaa.hww.core.MatchHandoff;
import dev.cjomaa.hww.core.SmartGamepad;
import dev.cjomaa.hww.drive.PedroDrive;
import dev.cjomaa.hww.hardware.Hardware;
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
import static dev.cjomaa.hww.commands.ControlCommands.*;

/**
 * Option C — Tier 3 (Full Competition Robot):
 * Opts into {@link Scheduler}, {@link dev.cjomaa.hww.commands.ControlCommands}, {@link PedroDrive},
 * and {@link Field} on top of the exact same Tier 1 &amp; Tier 2 building blocks.
 */
public class Tier3CompetitionRobot {
    public final Field field;
    public final PedroDrive drive;
    public final PositionControl lift;
    public final SmartServo claw;

    public Tier3CompetitionRobot(Hardware hw, Display display, Alliance alliance) {
        field = new Field(alliance, FieldSymmetry.MIRROR_Y, 90);
        drive = new PedroDrive(Constants.create(hw.getHardwareMap()), field);
        claw = hw.controlHub().servo(2);
        lift = hw.expansionHub().motor(0).positionControl()
                .unitsPerTick(GoBilda.yellowJacket(312)
                        .spool(1.5, DistanceUnit.INCH).inchesPerTick())
                .controller(PID.builder().kP(0.12).build())
                .travel(Travel.clamped(0, 30))
                .tolerance(0.25)
                .build();
        lift.resetPosition(0);

        display.show("Alliance", field::alliance);
        display.show("Height", lift::getPosition, "in");
        display.show("Pose", drive::getPose);
    }

    public Command grip(boolean closed) {
        return run(() -> claw.setPosition(closed ? 0.7 : 0.2)).requires(claw);
    }

    public Command score() {
        return sequence(moveTo(lift, 28), grip(false), waitSeconds(0.3), moveTo(lift, 0));
    }

    static void runAuto(LinearOpMode opMode, Alliance alliance) {
        try (Hardware hw = new Hardware(opMode.hardwareMap);
             Display display = Display.create(opMode.telemetry)) {

            Scheduler scheduler = new Scheduler();
            Tier3CompetitionRobot robot = new Tier3CompetitionRobot(hw, display, alliance);
            robot.drive.setPose(robot.field.fromRed(new Pose(-60, 12, 0)));

            while (opMode.opModeInInit()) {
                hw.invalidateCaches();
                robot.drive.update();
                scheduler.updateDuringInit();
                hw.updateControls();
                display.update();
            }
            if (opMode.isStopRequested()) return;

            scheduler.schedule(sequence(
                    robot.grip(true),
                    waitSeconds(0.3),
                    robot.drive.fromRed().lineTo(new Pose(-24, 24, 45)),
                    robot.score(),
                    robot.drive.fromRed().lineTo(new Pose(-12, 48, 90))));

            while (opMode.opModeIsActive()) {
                hw.invalidateCaches();
                robot.drive.update();
                scheduler.update();
                hw.updateControls();
                MatchHandoff.savePose(alliance, robot.drive.getPose());
                MatchHandoff.save("lift", robot.lift.getPosition());
                display.update();
            }
            scheduler.cancelAll();
        }
    }

    static void runTeleOp(LinearOpMode opMode, Alliance alliance) {
        try (Hardware hw = new Hardware(opMode.hardwareMap);
             Display display = Display.create(opMode.telemetry)) {

            SmartGamepad g1 = new SmartGamepad(opMode.gamepad1);
            SmartGamepad g2 = new SmartGamepad(opMode.gamepad2);
            Scheduler scheduler = new Scheduler();
            Tier3CompetitionRobot robot = new Tier3CompetitionRobot(hw, display, alliance);

            Pose handedOff = MatchHandoff.takePose(alliance);
            if (handedOff != null) {
                robot.drive.setPose(handedOff);
                Double liftHeight = MatchHandoff.take("lift");
                if (liftHeight != null) robot.lift.resetPosition(liftHeight);
            } else {
                robot.drive.setPose(new Pose(0, 0, robot.field.driverHeading()));
            }

            scheduler.setDefault(robot.drive.fieldCentric(
                    () -> -g1.leftStickY,
                    () -> -g1.leftStickX,
                    () -> -g1.rightStickX));

            while (opMode.opModeInInit()) {
                hw.invalidateCaches();
                g1.update();
                robot.drive.update();
                if (g1.optionPressed()) robot.drive.resetHeading();
                hw.updateControls();
                display.update();
            }
            if (opMode.isStopRequested()) return;

            while (opMode.opModeIsActive()) {
                hw.invalidateCaches();
                g1.update();
                g2.update();
                robot.drive.update();
                if (g2.aPressed()) scheduler.schedule(robot.grip(true));
                if (g2.bPressed()) scheduler.schedule(robot.grip(false));
                if (g2.yPressed()) scheduler.schedule(robot.score());
                if (g2.dpadDownPressed()) scheduler.schedule(moveTo(robot.lift, 0));
                scheduler.update();
                hw.updateControls();
                display.update();
            }
            scheduler.cancelAll();
        }
    }

    @Disabled @Autonomous(name = "Example: Option C — Red Auto")
    public static class RedAuto extends LinearOpMode {
        @Override public void runOpMode() { runAuto(this, Alliance.RED); }
    }

    @Disabled @Autonomous(name = "Example: Option C — Blue Auto")
    public static class BlueAuto extends LinearOpMode {
        @Override public void runOpMode() { runAuto(this, Alliance.BLUE); }
    }

    @Disabled @TeleOp(name = "Example: Option C — Red Drive")
    public static class RedDrive extends LinearOpMode {
        @Override public void runOpMode() { runTeleOp(this, Alliance.RED); }
    }

    @Disabled @TeleOp(name = "Example: Option C — Blue Drive")
    public static class BlueDrive extends LinearOpMode {
        @Override public void runOpMode() { runTeleOp(this, Alliance.BLUE); }
    }
}
