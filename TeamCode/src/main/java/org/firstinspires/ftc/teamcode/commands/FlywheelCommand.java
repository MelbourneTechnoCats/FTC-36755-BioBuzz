package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;

import java.util.function.DoubleSupplier;

public class FlywheelCommand extends CommandBase {
    private final FlywheelSubsystem shooter;
    private final DoubleSupplier velocitySupplier;

    public FlywheelCommand(
            final FlywheelSubsystem shooter,
            final DoubleSupplier velocitySupplier
    ) {
        this.shooter = shooter;
        this.velocitySupplier = velocitySupplier;
        addRequirements(shooter);
    }

    public FlywheelCommand(
            final FlywheelSubsystem shooter,
            final double velocity
    ) {
        this(shooter, () -> velocity);
    }

    @Override
    public void initialize() {
        shooter.run(velocitySupplier.getAsDouble());
    }

    @Override
    public void end(boolean interrupted) {
        shooter.run(0);
    }
}
