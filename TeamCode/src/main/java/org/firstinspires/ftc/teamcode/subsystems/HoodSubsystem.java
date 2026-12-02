package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;

public class HoodSubsystem extends ServoSubsystem {

    private static final double DEFAULT_POSITION = 1.0;

    public HoodSubsystem(final HardwareMap hardwareMap) {
        super(hardwareMap, RobotConstants.HOOD_SERVO_NAME, false /* TBD */);
        run(DEFAULT_POSITION);
    }
}
