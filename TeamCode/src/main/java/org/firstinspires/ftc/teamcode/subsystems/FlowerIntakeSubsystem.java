package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import com.seattlesolvers.solverslib.hardware.motors.CRServoGroup;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoExGroup;

import org.firstinspires.ftc.teamcode.RobotConstants;

public class FlowerIntakeSubsystem extends SubsystemBase {
    private final ServoEx rightFlowerServo;

    private final ServoEx leftFlowerServo;

    private final ServoExGroup flowerServoGroup;

    private static final double DRIVE_POSITION = 1.0;
    private static final double INTAKE_POSITION = 0.0;

    public FlowerIntakeSubsystem(final HardwareMap hardwareMap) {

        rightFlowerServo = new ServoEx(hardwareMap, RobotConstants.RIGHT_FLOWER_SERVO_NAME);
        leftFlowerServo = new ServoEx(hardwareMap, RobotConstants.LEFT_FLOWER_SERVO_NAME);
        rightFlowerServo.setInverted(true);

        flowerServoGroup = new ServoExGroup(leftFlowerServo, rightFlowerServo);

        flowerServoGroup.set(DRIVE_POSITION);
    }

    public void startFlowerIntake() {

       flowerServoGroup.set(INTAKE_POSITION);
    }

    public void stopFlowerIntake() {
        flowerServoGroup.set(DRIVE_POSITION);
    }
}
