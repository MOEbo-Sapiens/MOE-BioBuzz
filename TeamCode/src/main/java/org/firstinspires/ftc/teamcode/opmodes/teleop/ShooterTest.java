package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static com.pedropathing.ivy.commands.Commands.instant;

import static dev.nextftc.units.Units.RadiansPerSecond;
import static dev.nextftc.units.Units.RotationsPerSecond;

import com.acmerobotics.dashboard.FtcDashboard;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.MOEbot;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.mecanisms.Shooter;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.robot.triggers.Trigger;
import dev.nextftc.units.measuretypes.AngularVelocity;

@NextTeleop(name = "Shooter Test")
public class ShooterTest extends NextOpMode {
    private final MOEbot robot;
    private CommandGamepad gp1;

    private final Pose startPose = new Pose(141.5, 0);
    private double current = 0;
    private double maxCurrent = 0;

    double intakeSpeed = 1;

    double flywheelTarget = 1000;
    double hoodTarget = 0;
    double turretTarget = 0;

    public ShooterTest(MOEbot robot) {
        super(robot);
        this.robot = robot;

        robot.getFollower().setPose(startPose);
        Alliance.color = Alliance.BLUE;

        Telemetry.addBackend(FtcDashboard.getInstance().getTelemetry());
    }

    @Override
    public void start() {

        robot.startDrive(gamepad1);

        Trigger.Companion.getDefaultEventLoop().clear();
        gp1 = new CommandGamepad(gamepad1);

        gp1.leftBumper().onTrue(robot.getIntake().runIntake(1));
        gp1.rightBumper().onTrue(robot.getIntake().runIntake(-1));
        gp1.leftBumper().or(gp1.rightBumper()).onFalse(robot.getIntake().runIntake(0));

        gp1.circle().onTrue(robot.getFlywheel().activate());
        gp1.cross().onTrue(robot.getFlywheel().stop());

        gp1.dpadUp().onTrue(instant(() -> flywheelTarget += 100));
        gp1.dpadDown().onTrue(instant(() -> flywheelTarget -= 100));

        gp1.dpadRight().onTrue(instant(() -> {
            hoodTarget = Math.min(1, hoodTarget + 0.01);
            robot.getHood().setTargetPosition(hoodTarget);
        }));
        gp1.dpadLeft().onTrue(instant(() -> {
            hoodTarget = Math.max(0, hoodTarget - 0.01);
            robot.getHood().setTargetPosition(hoodTarget);
        }));

        gp1.triangle().onTrue(robot.getGateServo().open());
        gp1.triangle().onFalse(robot.getGateServo().close());

//        turretTarget = Math.atan2(141.5 - robot.getFollower().pose().y(),
//                141.5 - robot.getFollower().pose().x());
//        turretTarget -= follower.getHeading();
//        turretTarget = MathHelpers.wrapAngleRadians(turretTarget);
    }

    @Override
    public void periodic() {
        flywheelTarget += gp1.rightTrigger().getValue();
        flywheelTarget -= gp1.leftTrigger().getValue();

        robot.getFlywheel().setTargetAngularVelocity(RotationsPerSecond.of(flywheelTarget));

        Telemetry.log("Current Flyhweel Vel", robot.getFlywheel().getCurrentAngularVel());
        Telemetry.log("Target Flyhweel Vel", robot.getFlywheel().getTargetAngularVelocity());
        Telemetry.log("Target Flyhweel Ticks", flywheelTarget);
        Telemetry.log("Flywheel Current", robot.getFlywheel().getCurrent());

        Telemetry.log("Current Angular Vel", robot.getFlywheel().getCurrentAngularVel());
        Telemetry.log("Target Angular Vel", robot.getFlywheel().getTargetAngularVelocity());
        Telemetry.log("Flywheel Current", robot.getFlywheel().getCurrent());
        Telemetry.log("\n\nCurrent Hood angle", Math.toDegrees(robot.getHood().getCurrentHoodAngle()));
        Telemetry.log("\nCurrent Hood Servo Position", hoodTarget);
        Telemetry.log("\n pose", robot.getFollower().pose());
        Telemetry.log("intake speed", intakeSpeed);
//        Telemetry.log("turret offset", Math.toRadians(Turret.turretOffsetRad));
//        Telemetry.log("turretTarget", Math.toDegrees(turretTarget));
    }
}
