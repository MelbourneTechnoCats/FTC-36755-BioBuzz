package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.motors.MotorGroup;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;

public class FlywheelSubsystem extends SubsystemBase {
    private final MotorEx topLauncherMotor;

    private final MotorEx bottomLauncherMotor;

    private final MotorGroup launcherMotorGroup;

    private final double kP = 50.0;
    private final double kI = 0.0;
    private final double kD = 0.0;

    private final double kS = 76.73010381;
    private final double kV = 0.758362168;

    private static final double ENCODER_RESOLUTION = 28; // counts per rotation

    private static final double TARGET_VELOCITY_THRESHOLD = 50; // difference between target and actual velocity before we can start feeding

    public static final double MAX_TICKS_PER_SECOND = 1300.0;
    public static final double MAX_RPM = (MAX_TICKS_PER_SECOND / ENCODER_RESOLUTION) * 60;

    private final Telemetry dashboardTelemetry;

    public FlywheelSubsystem(final HardwareMap hardwareMap) {
        topLauncherMotor = new MotorEx(hardwareMap, RobotConstants.TOP_LAUNCHER_MOTOR_NAME, ENCODER_RESOLUTION, MAX_RPM);
        bottomLauncherMotor =  new MotorEx(hardwareMap, RobotConstants.BOTTOM_LAUNCHER_MOTOR_NAME, ENCODER_RESOLUTION, MAX_RPM);
        topLauncherMotor.setInverted(true);
        topLauncherMotor.setBuffer(1.0);
        bottomLauncherMotor.setBuffer(1.0);

        launcherMotorGroup = new MotorGroup(topLauncherMotor, bottomLauncherMotor);
        setFeedforwardCoefficients(kS, kV);
        setPIDCoefficients(kP, kI, kD);

        FtcDashboard dashboard = FtcDashboard.getInstance();
        dashboardTelemetry = dashboard.getTelemetry();
    }

    public void setFeedforwardCoefficients(double kS, double kV) {
        launcherMotorGroup.setFeedforwardCoefficients(kS, kV);
    }

    public void setPIDCoefficients(double kP, double kI, double kD) {
        launcherMotorGroup.setVeloCoefficients(kP, kI, kD);
    }

    private double targetVelocity = 0;

    public boolean isTargetVelocityReached() {
        return (targetVelocity > 0 && getVelocity() > targetVelocity - TARGET_VELOCITY_THRESHOLD);
    }

    @Override
    public void periodic() {
        dashboardTelemetry.addData("Shooter Target Velocity", targetVelocity);
        dashboardTelemetry.addData("Shooter Target Threshold", targetVelocity - TARGET_VELOCITY_THRESHOLD);
        dashboardTelemetry.addData("Shooter Current Velocity", getVelocity());
        dashboardTelemetry.addData("Shooter Power", getPower());
        dashboardTelemetry.update();

        if (targetVelocity == 0) { // zero target velocity - let the motor coast down instead of forcing velocity to zero using PID
            launcherMotorGroup.setRunMode(Motor.RunMode.RawPower);
            launcherMotorGroup.set(0);
        } else {
            launcherMotorGroup.setRunMode(Motor.RunMode.VelocityControl);
            launcherMotorGroup.set(targetVelocity / MAX_TICKS_PER_SECOND);
        }
    }

    public void run(double targetVelocity) { // in ticks per second
        this.targetVelocity = targetVelocity;
    }

    public double getVelocity() { // in ticks per second
        return topLauncherMotor.getCorrectedVelocity();
    }

    public double getPower() {
        return topLauncherMotor.get();
    }

    public double getCurrent() {
        return topLauncherMotor.getCurrent(CurrentUnit.AMPS) + bottomLauncherMotor.getCurrent(CurrentUnit.AMPS);
    }
}
