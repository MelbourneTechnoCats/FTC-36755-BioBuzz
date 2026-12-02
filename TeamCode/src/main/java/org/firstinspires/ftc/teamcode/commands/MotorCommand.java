package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.MotorSubsystem;

import java.util.function.DoubleSupplier;

public class MotorCommand extends CommandBase {
    private final MotorSubsystem motor;
    private final DoubleSupplier powerSupplier;

    public MotorCommand(
            final MotorSubsystem motor,
            final DoubleSupplier powerSupplier
    ) {
        this.motor = motor;
        this.powerSupplier = powerSupplier;
        addRequirements(motor);
    }

    public MotorCommand(
            final MotorSubsystem motor,
            final double power
    ) {
        this(motor, () -> power);
    }

    @Override
    public void initialize() {

    }

    @Override
    public void execute() {
        motor.run(powerSupplier.getAsDouble());
    }

    @Override
    public void end(boolean interrupted) {
        motor.run(0);
    }
}
