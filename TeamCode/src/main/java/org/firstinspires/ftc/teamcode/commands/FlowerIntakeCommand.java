package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.FlowerIntakeSubsystem;

public class FlowerIntakeCommand extends CommandBase {
    private final FlowerIntakeSubsystem flowerIntake;

    private boolean state;
    private boolean stateSpecified = false;
    public FlowerIntakeCommand(final FlowerIntakeSubsystem flowerIntake) {
        this.flowerIntake = flowerIntake;
        addRequirements(flowerIntake);
    }

    public FlowerIntakeCommand(final FlowerIntakeSubsystem flowerIntake, boolean state) {
        this(flowerIntake);
        stateSpecified = true;
        this.state = state;
    }

    @Override
    public void initialize() {
        if (stateSpecified) {
            if (state)
                flowerIntake.startFlowerIntake();
            else
                flowerIntake.stopFlowerIntake();
        } else {
            flowerIntake.startFlowerIntake();
        }
    }

    @Override
    public boolean isFinished() {
        return stateSpecified;
    }

    @Override
    public void end(boolean interrupted) {
        if (!stateSpecified)
            flowerIntake.stopFlowerIntake();
    }
}
