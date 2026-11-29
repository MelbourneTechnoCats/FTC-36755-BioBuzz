package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.geometry.Pose2d;
import com.seattlesolvers.solverslib.geometry.Vector2d;
import com.seattlesolvers.solverslib.util.MathUtils;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class DriveSubsystem extends SubsystemBase {
    private final Follower follower;

    public DriveSubsystem(
            final HardwareMap hardwareMap
    ) {
        follower = Constants.createFollower(hardwareMap);
    }

    public void driveRobotCentric(double forward, double strafe, double rotate, boolean hold) {
        if (hold) {
            ManualDrive.driveOrHold(
                    follower,
                    forward, -strafe, -rotate
            );
        } else {
            follower.manual(forward, -strafe, -rotate);
        }
    }

    public void driveRobotCentric(double forward, double strafe, double rotate) {
        driveRobotCentric(forward, strafe, rotate, true); // default to hold
    }

    public void setPose(Pose2d pose) {
        follower.setPose(new Pose(pose.getX(), pose.getY(), pose.getHeading()));
    }

    public Pose2d getPose() {
        Pose pose = follower.pose();
        return new Pose2d(
                pose.x(), pose.y(),
                pose.heading() // Pose2d assumes heading in radians
        );
    }

    public void resetHeading(double degrees) {
        follower.setHeading(Math.toRadians(degrees));
    }

    public void resetHeading() {
        resetHeading(0);
    }

    public void driveFieldCentric(double forward, double strafe, double rotate, boolean hold) {
        DrivePowers powers = ManualDrive.fieldCentric(forward, -strafe, -rotate, follower.pose().heading());
        if (hold)
            ManualDrive.driveOrHold(follower, powers);
        else
            follower.manual(powers);
    }

    public void driveFieldCentric(double forward, double strafe, double rotate) {
        driveFieldCentric(forward, strafe, rotate, true); // default to hold
    }

    @Override
    public void periodic() {
        follower.update();
    }

    public static final double CELL_X = 60;
    public static final double CELL_Y_CLOSE = 60;
    public static final double CELL_Y_FAR = 144 - CELL_Y_CLOSE;

    public Vector2d getTargetPosition() {
        Pose2d pose = getPose();
        return new Vector2d(CELL_X, (pose.getY() > 72) ? CELL_Y_FAR : CELL_Y_CLOSE);
    }
    public Vector2d getTargetVector() {
        Vector2d targetPosition = getTargetPosition();
        Vector2d currentPosition = new Vector2d(getPose());
        return targetPosition.minus(currentPosition);
    }

    public double getTargetDistance() {
        return getTargetVector().magnitude();
    }

    public double getTargetHeading() {
        return MathUtils.normalizeRadians(getTargetVector().angle() + Math.PI, true);
    }

    public void hold(Pose2d pose) {
        follower.hold(new Pose(pose.getX(), pose.getY(), pose.getHeading()));
    }

    public void hold(double headingRad) {
        Pose2d pose = getPose();
        hold(new Pose2d(pose.getX(), pose.getY(), headingRad));
    }
}
