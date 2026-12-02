package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.ParallelCommandGroup;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;

import java.util.function.DoubleSupplier;

public class IntakeCommand extends ParallelCommandGroup {
    public IntakeCommand(final IntakeSubsystem intake, final TransferSubsystem transfer, double power) {
        addCommands(
                new MotorCommand(intake, power),
                new MotorCommand(transfer, power)
        );
    }

    public IntakeCommand(final IntakeSubsystem intake, final TransferSubsystem transfer, DoubleSupplier powerSupplier) {
        addCommands(
                new MotorCommand(intake, powerSupplier),
                new MotorCommand(transfer, powerSupplier)
        );
    }
}
