package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;

import org.firstinspires.ftc.teamcode.RobotConstants;

public class GateSubsystem extends SubsystemBase {
    private final CRServo gateServo;

    private static final double STOP_POSITION = 0;
    private static final double FEED_POSITION = -0.2;

    public GateSubsystem(final HardwareMap hardwareMap) {
        gateServo = new CRServo(hardwareMap, RobotConstants.GATE_SERVO_NAME);
    }

    public void startFeed() {
        gateServo.set(FEED_POSITION);
    }

    public void stopFeed() {
        gateServo.set(STOP_POSITION);
    }
}
