package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.util.MathUtils;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

public class AlignToTargetCommand extends CommandBase {
    private final DriveSubsystem drivetrain;

    public static final double HEADING_TOLERANCE = Math.toRadians(5);

    public AlignToTargetCommand(final DriveSubsystem drivetrain) {
        this.drivetrain = drivetrain;
        addRequirements(this.drivetrain);
    }

    private double targetHeading;

    @Override
    public void initialize() {
        targetHeading = drivetrain.getTargetHeading();
        drivetrain.hold(targetHeading);
    }

    @Override
    public boolean isFinished() {
        double error = MathUtils.normalizeRadians(drivetrain.getPose().getHeading() - targetHeading, false);
        return Math.abs(error) <= HEADING_TOLERANCE;
    }
}
