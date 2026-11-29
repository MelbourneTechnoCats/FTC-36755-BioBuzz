package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.GateSubsystem;

public class FeedCommand extends CommandBase {
    private final GateSubsystem gate;

    public FeedCommand(final GateSubsystem gate) {
        this.gate = gate;
        addRequirements(gate);
    }

    @Override
    public void initialize() {
        gate.startFeed();
    }

    @Override
    public void end(boolean interrupted) {
        gate.stopFeed();
    }
}
