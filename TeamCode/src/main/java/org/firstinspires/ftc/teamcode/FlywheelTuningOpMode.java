package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

@TeleOp(name = "Flywheel Tuning")
public class FlywheelTuningOpMode extends CommandOpMode {
    private FlywheelSubsystem flywheel;

    private final double KS_RAMP_STEP = 100;

    private double kS = 0;

    private GamepadEx driverGamepad;

    @Override
    public void initialize() {
        flywheel = new FlywheelSubsystem(hardwareMap);
        register(flywheel);

        flywheel.setPIDCoefficients(0, 0, 0);
        flywheel.setFeedforwardCoefficients(kS, 0);

        driverGamepad = new GamepadEx(gamepad1);
    }

    @Override
    public void preRun() {
        flywheel.run(1);

        driverGamepad.getGamepadButton(GamepadKeys.Button.DPAD_UP).whenPressed(() -> {
            kS += KS_RAMP_STEP;
            flywheel.setFeedforwardCoefficients(kS, 0);
        });
        driverGamepad.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).whenPressed(() -> {
            kS -= KS_RAMP_STEP;
            flywheel.setFeedforwardCoefficients(kS, 0);
        });
    }

    @Override
    public void run() {
        super.run();

        telemetry.addData("kS", kS);
        telemetry.addData("Velocity", flywheel.getVelocity());
        telemetry.addData("Set power to motor", flywheel.getPower());
        telemetry.update();
    }
}
