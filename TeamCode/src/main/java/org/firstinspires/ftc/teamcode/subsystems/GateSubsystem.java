package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.teamcode.RobotConstants;

public class GateSubsystem extends ServoSubsystem {
    private static final double STOP_POSITION = 1.0;
    private static final double FEED_POSITION = 0.0;

    public GateSubsystem(final HardwareMap hardwareMap) {
        super(hardwareMap, RobotConstants.GATE_SERVO_NAME, false);
        stopFeed();
    }

    public void startFeed() {
        servo.set(FEED_POSITION);
    }

    public void stopFeed() {
        servo.set(STOP_POSITION);
    }
}
