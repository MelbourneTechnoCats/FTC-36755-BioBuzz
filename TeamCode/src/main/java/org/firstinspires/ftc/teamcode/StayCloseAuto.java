package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.commands.FlowerIntakeCommand;
import org.firstinspires.ftc.teamcode.commands.IntakeCommand;
import org.firstinspires.ftc.teamcode.commands.ShootCommand;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.GateSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;

@Autonomous
public class StayCloseAuto extends GeneralAuto {


    // Max time we allow the robot to wait for far tag to tip
    private static final int TAG_WAIT_MAX_SECONDS = 18;

    // Time to wait after seeing the far tag before we shoot (giving the hive time to finish the tip)
    private static final long TAG_SEEN_DELAY_MS = 2000;

    // The max time the robot will wait at the far shooting spot for the far tag to appear. If the tag
    // is seen it waits TAG_SEEN_DELAY_MS and then shoots; if this time is reached first it shoots straight away
    private int tagWaitSeconds = 15;

    public StayCloseAuto() {
        startingPose = new Pose(60, 12, Math.toRadians(90));
        maxCycles = 3;
    }

    @Override
    protected void handleExtraConfig(GamepadEx gamepad) {
        // Use up and down key to change how long we wait for the first tip
        if (gamepad.wasJustPressed(GamepadKeys.Button.DPAD_UP)) {
            tagWaitSeconds = Math.min(tagWaitSeconds + 1, TAG_WAIT_MAX_SECONDS);
        }
        if (gamepad.wasJustPressed(GamepadKeys.Button.DPAD_DOWN)) {
            tagWaitSeconds = Math.max(tagWaitSeconds - 1, 0);
        }
        telemetry.addData("Wait time before second cycle (up/down to change)", "%d s", tagWaitSeconds);
    }

    @Override
    protected SequentialCommandGroup buildAuto() {
        atFar = false;

        Command gardenIntakeCommand =
                new ParallelDeadlineGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, shootClose2GardenPath, true),
                                new FollowPathCommand(follower, garden2GardenRunupPath, true),
                                new FollowPathCommand(follower, gardenRunup2GardenPath, true)
                        ),
                        new IntakeCommand(intake, transfer, INTAKE_POWER)
                ).withTimeout(GARDEN_INTAKE_MAX_TIME);

        Path shootPath = Paths.line(startingPose, shootPoseClose).linear(startingPose, shootPoseFar);

        SequentialCommandGroup auto = new SequentialCommandGroup(
                // Move to shooting spot
                new FollowPathCommand(follower, shootPath, true),
                // Shoots preloads in close hive for tip
                new ShootCommand(flywheel, transfer, gate, RobotConstants.SHOOT_SPEED_CLOSE)
                                                                // cycle 1: preload
        );

        if (cycles >= 2) auto.addCommands(
                // Intakes from close garden and returns to close shoot position
                new ParallelDeadlineGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, shootClose2CloseFlowerPath),
                                new WaitCommand(INTAKE_RUN_TIME)
                        ),
                        new FlowerIntakeCommand(flowerIntake, true),
                        new IntakeCommand(intake, transfer, INTAKE_POWER)
                ).withTimeout(INTAKE_MAX_TIME),
                spinUpFlywheel(),
                leaveFlower(new FollowPathCommand(follower, closeFlower2ShootClosePath)),
                // If we see the tag, shoot after a slight delay
                new ConditionalCommand(new WaitCommand(TAG_SEEN_DELAY_MS), new InstantCommand(),
                        () -> isTagVisible(closeTagIds)),
                getShootCommand());                             // cycle 2: close flower

        if (cycles >= 3) auto.addCommands(
                //Intakes from garden and shoots
                gardenIntakeCommand, spinUpFlywheel(), gardenToShoot() // cycle 3: garden
        );
        return auto;
    }
}
