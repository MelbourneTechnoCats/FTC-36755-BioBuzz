package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.GateSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.utilities.ShooterTargeting;

import java.util.function.DoubleSupplier;

public class ShootCommand extends ParallelCommandGroup {
    private static final double TRANSFER_POWER = 1.0;

    public ShootCommand(
            final FlywheelSubsystem flywheel,
            final TransferSubsystem transfer,
            final GateSubsystem gate,
            final DoubleSupplier velocitySupplier
    ) {
        addCommands(
                new FlywheelCommand(flywheel, velocitySupplier),
                new WaitUntilCommand(flywheel::isTargetVelocityReached)
                    .andThen(new ParallelCommandGroup(
                            new FeedCommand(gate),
                            new MotorCommand(transfer, TRANSFER_POWER)
                    ))
        );
    }

    public ShootCommand(
            final FlywheelSubsystem flywheel,
            final TransferSubsystem transfer,
            final GateSubsystem gate,
            double velocity
    ) {
        this(flywheel, transfer, gate, () -> velocity);
    }
}
