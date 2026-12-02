package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.GateSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.utilities.ShooterTargeting;

public class AutoShootCommand extends ParallelCommandGroup {
    private double flywheelSpeed;

    private static final double TRANSFER_POWER = 1.0;

    public AutoShootCommand(
            final DriveSubsystem drivetrain,
            final FlywheelSubsystem flywheel,
            final TransferSubsystem transfer,
            final GateSubsystem gate
            ) {
        addCommands(
                new InstantCommand(() -> {
                    flywheelSpeed = ShooterTargeting.calculateVelocity(drivetrain.getTargetDistance());
                }).andThen(new FlywheelCommand(flywheel, () -> flywheelSpeed)),
                new ParallelCommandGroup(
                        new AlignToTargetCommand(drivetrain),
                        new WaitUntilCommand(flywheel::isTargetVelocityReached)
                ).andThen(new ParallelCommandGroup(
                        new FeedCommand(gate),
                        new MotorCommand(transfer, TRANSFER_POWER)
                ))
        );
    }
}
