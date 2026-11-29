package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.geometry.Pose2d;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public class DriveCommand extends CommandBase {
    private final DriveSubsystem drive;
    private final DoubleSupplier forwardSupplier;
    private final DoubleSupplier strafeSupplier;
    private final DoubleSupplier rotateSupplier;

    private final BooleanSupplier modeSupplier;
    private final BooleanSupplier holdSupplier;

    public DriveCommand(
            DriveSubsystem drive,
            BooleanSupplier modeSupplier,
            BooleanSupplier holdSupplier,
            DoubleSupplier forwardSupplier,
            DoubleSupplier strafeSupplier,
            DoubleSupplier rotateSupplier
    ) {
        this.modeSupplier = modeSupplier;
        this.holdSupplier = holdSupplier;
        this.forwardSupplier = forwardSupplier;
        this.strafeSupplier = strafeSupplier;
        this.rotateSupplier = rotateSupplier;
        this.drive = drive;

        addRequirements(drive);
    }

    public DriveCommand(
            DriveSubsystem drive,
            boolean isFieldCentric, boolean hold,
            DoubleSupplier forwardSupplier,
            DoubleSupplier strafeSupplier,
            DoubleSupplier rotateSupplier
    ) {
        this(drive, () -> isFieldCentric, () -> hold, forwardSupplier, strafeSupplier, rotateSupplier);
    }

    @Override
    public void initialize() {

    }

    @Override
    public void execute() {
        double forward = forwardSupplier.getAsDouble();
        double strafe = strafeSupplier.getAsDouble();
        double rotate = rotateSupplier.getAsDouble();
        boolean hold = holdSupplier.getAsBoolean();

        if (modeSupplier.getAsBoolean())
            drive.driveFieldCentric(forward, strafe, rotate, hold);
        else
            drive.driveRobotCentric(forward, strafe, rotate, hold);
    }

    @Override
    public void end(boolean interrupted) {
        drive.driveRobotCentric(0, 0, 0);
    }
}
