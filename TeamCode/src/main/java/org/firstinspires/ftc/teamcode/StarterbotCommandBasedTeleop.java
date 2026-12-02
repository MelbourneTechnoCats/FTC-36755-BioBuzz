package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.geometry.Pose2d;

import org.firstinspires.ftc.teamcode.commands.AlignToTargetCommand;
import org.firstinspires.ftc.teamcode.commands.AutoShootCommand;
import org.firstinspires.ftc.teamcode.commands.DriveCommand;
import org.firstinspires.ftc.teamcode.commands.FlowerIntakeCommand;
import org.firstinspires.ftc.teamcode.commands.IntakeCommand;
import org.firstinspires.ftc.teamcode.commands.FlywheelCommand;
import org.firstinspires.ftc.teamcode.commands.MotorCommand;
import org.firstinspires.ftc.teamcode.commands.ShootCommand;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FlowerIntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.GateSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.HoodSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.utilities.ShooterTargeting;

@TeleOp(name = "Command-Based Teleop", group = "StarterBot")
public class StarterbotCommandBasedTeleop extends CommandOpMode {
    private DriveSubsystem drive;
    private IntakeSubsystem intake;
    private TransferSubsystem transfer;
    private FlywheelSubsystem flywheel;
    private GateSubsystem gate;
    private HoodSubsystem hood;

    private FlowerIntakeSubsystem flowerIntake;

    private GamepadEx driverGamepad;
    private GamepadEx mechGamepad;

    private final double SHOOTER_CHANGE_STEP = 25;
    private final double SHOOTER_MIN_SPEED = 250;

    private double shootSpeedClose = RobotConstants.SHOOT_SPEED_CLOSE;

    private double shootSpeedFar = RobotConstants.SHOOT_SPEED_FAR;

    private boolean isFieldCentric = true;

    private boolean suppressHold = false;

    private double getIntakePower() {
        double power = (
                driverGamepad.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER)
                        - driverGamepad.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER)
        );
        return power;
    }

    @Override
    public void initialize() {
        drive = new DriveSubsystem(hardwareMap);
        register(drive); // must be done before setting default command!

        try {
            intake = new IntakeSubsystem(hardwareMap);
            register(intake);
        } catch (Exception e) {

        }

        try {
            transfer = new TransferSubsystem(hardwareMap);
            register(transfer);
        } catch (Exception e) {

        }

        try {
            flywheel = new FlywheelSubsystem(hardwareMap);
            register(flywheel);

            gate = new GateSubsystem(hardwareMap);
            register(gate);
        } catch (Exception e) {
            flywheel = null;
            gate = null;
        }

        try {
            hood = new HoodSubsystem(hardwareMap);
            register(hood);
        } catch (Exception e) {

        }

        try{
            flowerIntake = new FlowerIntakeSubsystem(hardwareMap);
            register(flowerIntake);
        } catch (Exception e) {

        }


        driverGamepad = new GamepadEx(gamepad1);
        mechGamepad = new GamepadEx(gamepad2);

        drive.setDefaultCommand(new DriveCommand(
                drive,
                () -> isFieldCentric,
                () -> {
                    boolean hold = !suppressHold;
                    suppressHold = false;
                    return hold;
                },
                () -> driverGamepad.getLeftY(),
                () -> driverGamepad.getLeftX(),
                () -> driverGamepad.getRightX()
        ));

        if(intake != null){
            intake.setDefaultCommand(new MotorCommand(
                    intake, this::getIntakePower
            ));
        }

        if(transfer != null){
            transfer.setDefaultCommand(new MotorCommand(
                    transfer, this::getIntakePower
            ));
        }

        driverGamepad.getGamepadButton(GamepadKeys.Button.PS)
                .whenPressed(() -> {
                    isFieldCentric = !isFieldCentric;
                });
        driverGamepad.getGamepadButton(GamepadKeys.Button.TRIANGLE)
                .whenPressed(new InstantCommand(
                        () -> {
                            drive.resetHeading();
                            suppressHold = true;
                        },
                        drive
                ));

        driverGamepad.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                .whenPressed(new FlowerIntakeCommand(flowerIntake, false));
        driverGamepad.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(new FlowerIntakeCommand(flowerIntake, true));

        if (flywheel != null) {
            GamepadButton rightBumper = mechGamepad.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER);
            GamepadButton leftBumper = mechGamepad.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER);

            rightBumper
                    .and(leftBumper.negate())
                    .whileActiveContinuous(new ShootCommand(flywheel, transfer, gate, () -> shootSpeedClose));


            leftBumper
                    .and(rightBumper.negate())
                    .whileActiveContinuous(new ShootCommand(flywheel, transfer, gate, () -> shootSpeedFar));

            leftBumper
                    .and(rightBumper)
                    .whileActiveContinuous(new AutoShootCommand(drive, flywheel, transfer, gate));

            mechGamepad.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                    .whenPressed(() -> {
                        double newSpeed = shootSpeedClose + SHOOTER_CHANGE_STEP;
                        if (newSpeed <= FlywheelSubsystem.MAX_TICKS_PER_SECOND) {
                            shootSpeedClose = newSpeed;
                        }
                    });
            mechGamepad.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
                    .whenPressed(() -> {
                        double newSpeed = shootSpeedClose - SHOOTER_CHANGE_STEP;
                        if (newSpeed >= SHOOTER_MIN_SPEED) {
                            shootSpeedClose = newSpeed;
                        }
                    });

            mechGamepad.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                    .whenPressed(() -> {
                        double newSpeed = shootSpeedFar + SHOOTER_CHANGE_STEP;
                        if (newSpeed <= FlywheelSubsystem.MAX_TICKS_PER_SECOND) {
                            shootSpeedFar = newSpeed;
                        }
                    });
            mechGamepad.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                    .whenPressed(() -> {
                        double newSpeed = shootSpeedFar - SHOOTER_CHANGE_STEP;
                        if (newSpeed >= SHOOTER_MIN_SPEED) {
                            shootSpeedFar = newSpeed;
                        }
                    });
        }
    }

    @Override
    public void preRun() {
        drive.setPose(RobotState.robotPose); // pose setting must be done in preRun(), otherwise pinpoint.resetPosAndIMU() will reset the pose too
    }

    @Override
    public void run() {
        super.run();

        telemetry.addData("Distance to target shooting position", drive.getTargetDistance());

        // publish robot position data
        Pose2d pose = drive.getPose();
        telemetry.addData("Current pose", "heading: %.2f deg, X: %.2f in, Y: %.2f in", Math.toDegrees(pose.getHeading()), pose.getX(), pose.getY());
        RobotState.updateRobotPose(pose);

        telemetry.addData("Field-Centric", isFieldCentric);
        telemetry.addData("Close Shooter speed (Dpad Up and Down)", shootSpeedClose);
        telemetry.addData("Far Shooter speed (Dpad Left and Right)", shootSpeedFar);

        telemetry.addData("Intake current (A)", intake.getCurrent());
        telemetry.addData("Transfer current (A)", transfer.getCurrent());
        telemetry.addData("Top+bottom flywheel current (A)", transfer.getCurrent());

        telemetry.update();
    }
}
