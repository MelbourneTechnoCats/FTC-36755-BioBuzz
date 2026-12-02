package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.teamcode.RobotConstants;

public class GateSubsystem extends SubsystemBase {
    private final ServoEx gateServo;

    private static final double STOP_POSITION = 1.0;
    private static final double FEED_POSITION = 0.0;

    public GateSubsystem(final HardwareMap hardwareMap) {
        gateServo = new ServoEx(hardwareMap, RobotConstants.GATE_SERVO_NAME);
        stopFeed();
    }

    public void startFeed() {
        gateServo.set(FEED_POSITION);
    }

    public void stopFeed() {
        gateServo.set(STOP_POSITION);
    }
}
