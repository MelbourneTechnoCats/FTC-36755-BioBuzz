package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

public class ServoSubsystem extends SubsystemBase {
    protected ServoEx servo;

    public ServoSubsystem(final HardwareMap hardwareMap, final String name, boolean inverted) {
        servo = new ServoEx(hardwareMap, name);
        servo.setInverted(inverted);
    }

    public ServoSubsystem(final HardwareMap hardwareMap, final String name) {
        this(hardwareMap, name, false);
    }

    public void run(double position) {
        servo.set(position);
    }
}
