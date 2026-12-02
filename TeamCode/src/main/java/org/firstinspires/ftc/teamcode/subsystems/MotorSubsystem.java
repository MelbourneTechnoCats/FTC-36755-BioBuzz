package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import com.seattlesolvers.solverslib.hardware.motors.CRServoGroup;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.teamcode.RobotConstants;

public class MotorSubsystem extends SubsystemBase {
    private final Motor motor;

    public MotorSubsystem(
            final HardwareMap hardwareMap,
            final String name
    ) {
        motor = new Motor(hardwareMap, name, Motor.GoBILDA.RPM_117);
    }

    public void run(double power) {
        motor.set(power);
    }
}
