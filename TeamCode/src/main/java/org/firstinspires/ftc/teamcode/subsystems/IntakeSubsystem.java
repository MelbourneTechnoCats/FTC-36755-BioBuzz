package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;

public class IntakeSubsystem extends MotorSubsystem {
    public IntakeSubsystem(final HardwareMap hardwareMap) {
        super(hardwareMap, RobotConstants.INTAKE_MOTOR_NAME);
//        motor.setInverted(true);
    }
}
