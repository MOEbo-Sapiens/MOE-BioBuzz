package org.firstinspires.ftc.teamcode.opmodes.teleop;


import com.acmerobotics.dashboard.FtcDashboard;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.MOEbot;
import org.firstinspires.ftc.teamcode.helpers.VelocityCompensationCalculator;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.robot.triggers.Trigger;

@NextTeleop(name = "Tele")
public class Tele extends NextOpMode {
    private final MOEbot robot;

    private final Pose startPose = new Pose(72, 72, Math.toRadians(180));
    private final double lastTurretTicksAtEndOfAuto = -999999;

    public Tele(MOEbot robot) {
        super(robot);
        this.robot = robot;

        robot.getFollower().setPose(startPose);
        Alliance.color = Alliance.BLUE;

        Telemetry.addBackend(FtcDashboard.getInstance().getTelemetry());



        //setPoses();

    }
    //default startPose
    //length: 15.28
    //width: 15.12

    // Init loop
    @Override
    public void disabledPeriodic(){

    }


    // Run once, after play button clicked
    @Override
    public void start() {
        robot.startDrive(gamepad1);
        // Very hacky. Work on abstracting away later...
        Trigger.Companion.getDefaultEventLoop().clear();
        CommandGamepad gp1 = new CommandGamepad(gamepad1);

        //Intake
        gp1.leftBumper().onTrue(robot.getIntake().runIntake(1));
        gp1.rightBumper().onTrue(robot.getIntake().runIntake(-1));
        gp1.leftBumper().or(gp1.rightBumper()).onFalse(robot.getIntake().runIntake(0));

//        robot.getFlywheel().activate().schedule();
//        robot.getTurret().activate().schedule();

//        robot.getShooter();

        //setPoses();

        //setColor();
    }

    //void setPoses();

    //void setColor();

    @Override
    public void periodic() {
        robot.getFollower().update();

        //TODO Test
        if(robot.getIntake().isBeamBroken()) gamepad1.rumble(50);

        Telemetry.log("gamepady", gamepad1.left_stick_y);
        Telemetry.log("position", robot.getFollower().pose());
    }
}