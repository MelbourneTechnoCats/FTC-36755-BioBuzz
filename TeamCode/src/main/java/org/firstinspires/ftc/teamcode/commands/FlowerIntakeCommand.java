package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.FlowerIntakeSubsystem;

public class FlowerIntakeCommand extends CommandBase {
    private final FlowerIntakeSubsystem flowerIntake;

    public FlowerIntakeCommand(final FlowerIntakeSubsystem flowerIntake) {
        this.flowerIntake = flowerIntake;
        addRequirements(flowerIntake);
    }

    @Override
    public void initialize() {
        flowerIntake.startFlowerIntake();
    }

    @Override
    public void end(boolean interrupted) {
        flowerIntake.stopFlowerIntake();
    }
}
