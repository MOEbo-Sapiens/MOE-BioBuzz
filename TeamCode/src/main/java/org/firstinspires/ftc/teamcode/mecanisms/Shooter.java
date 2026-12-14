package org.firstinspires.ftc.teamcode.mecanisms;

import static com.pedropathing.ivy.commands.Commands.instant;
import static dev.nextftc.units.Units.DegreesPerSecond;
import static dev.nextftc.units.Units.RadiansPerSecond;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.helpers.VelocityCompensationCalculator;
import org.firstinspires.ftc.teamcode.opmodes.teleop.Tele;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.Telemetry;
import dev.nextftc.units.measuretypes.AngularVelocity;

public class Shooter implements Mechanism {
    public static double distance(Pose launchPose, Pose goalPose) {
        return Math.hypot(goalPose.x() - launchPose.x(), goalPose.y() - launchPose.y());
    }

    //Tolerances
    public static int flywheelToleranceTicks = 60;
    public static double turrentToleranceDegrees = 6.7;
    public static double hoodToleranceDegrees = 2.0;

    //Gate Positions
    public static double openGatePosition = 0.4;
    public static double closedGatePosition = 0.48;

    Hood hood;
    Flywheel flywheel;
    Turret turret;
    NextServo gateServo;
    Pose goalPose;

    public double lastTurretAngle;

    public Shooter() {
        hood = new Hood();
        flywheel = new Flywheel();
        turret = new Turret();
    }

    public void updateShootingSubsystems(Pose pose, Pose goalPose, Vector2D velocity, double angularVel, Telemetry telemetry) {
        VelocityCompensationCalculator.ShotParameters shotParameters = VelocityCompensationCalculator.calculate(
                pose,
                velocity,
                angularVel,
                goalPose
        );

        lastTurretAngle = shotParameters.turretAngle;

        flywheel.setTargetAngularVelocity(RadiansPerSecond.of(shotParameters.flywheelTicks));
        hood.setHoodAngle(shotParameters.hoodAngle);
        turret.setTurretAngle(shotParameters.turretAngle);
    }

    public void setTurretAngle(double angle) {
        turret.setTurretAngle(angle);
    }

    public boolean isReadyToShoot() {
        return Math.abs(flywheel.getTargetAngularVelocity().getMagnitude() - flywheel.getCurrentAngularVel().getMagnitude()) < flywheelToleranceTicks;
    }

    public void activate() {
        flywheel.activate().schedule();
    }

    public void intakingPos() {
        flywheel.stop();
        turret.setTurretAngle(0);
        hood.setHoodAngle(Hood.MIN_HOOD_ANGLE);
    }

    public Command deactivate() {
        return instant(() -> flywheel.stop());
    }

    public void setOpenGatePosition() { gateServo.setPosition(openGatePosition); }
    public void setCloseGatePosition() { gateServo.setPosition(closedGatePosition); }

    public double getTurretPos() { return turret.getTargetPosition(); }
    public double getTurretAngle() { return turret.getTargetAngle(); }
    public double getCurrentTurretAngle() { return turret.getCurrentAngle(); }
    public double getFlywheelAngularVelocity() { return flywheel.getCurrentAngularVel().getMagnitude(); }
    public double getFlywheeelTargetAngularVelocity() { return flywheel.getTargetAngularVelocity().getMagnitude(); }
    public double getHoodAngle() { return hood.getCurrentHoodAngle(); }
    public double getCurrent() {return flywheel.getCurrent().getBaseUnitMagnitude();}

    public boolean isFlywheelReady() {
        return flywheel.isReady();
    }
}
