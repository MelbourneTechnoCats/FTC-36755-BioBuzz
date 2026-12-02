package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;

public class TransferSubsystem extends MotorSubsystem {
    public TransferSubsystem(final HardwareMap hardwareMap) {
        super(hardwareMap, RobotConstants.TRANSFER_MOTOR_NAME);
    }
}
