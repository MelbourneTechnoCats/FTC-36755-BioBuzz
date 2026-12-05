package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

@Autonomous
public class StayFarAuto extends GeneralAuto {

    // Max time we allow the robot to wait for far tag to tip
    private static final int TAG_WAIT_MAX_SECONDS = 18;

    // Time to wait after seeing the far tag before we shoot (giving the hive time to finish the tip)
    private static final long TAG_SEEN_DELAY_MS = 2000;

    // The max time the robot will wait at the far shooting spot for the far tag to appear. If the tag
    // is seen it waits TAG_SEEN_DELAY_MS and then shoots; if this time is reached first it shoots straight away
    private int tagWaitSeconds = 15;

    public StayFarAuto() {
        startingPose = new Pose(64.40, 135.07, Math.toRadians(90)); /* used to be (60, 132) */
        maxCycles = 2;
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
        telemetry.addData("Wait time before first cycle (up/down to change)", "%d s", tagWaitSeconds);
    }

    @Override
    protected SequentialCommandGroup buildAuto() {
        atFar = true;

        Path shootPath = Paths.line(startingPose, shootPoseFar).linear(startingPose, shootPoseFar);

        SequentialCommandGroup auto = new SequentialCommandGroup(
                // Move to shooting spot
                new FollowPathCommand(follower, shootPath, true),
                // Wait for tag to be visible or tagWaitTime reached
                new WaitUntilCommand(() -> isTagVisible(farTagIds)).withTimeout(tagWaitSeconds * 1000L),
                // If we see the tag, shoot after a slight delay
                new ConditionalCommand(new WaitCommand(TAG_SEEN_DELAY_MS), new InstantCommand(),
                        () -> isTagVisible(farTagIds)),
                getShootCommand()                                    // cycle 1: preload
        );

        if (cycles >= 2) auto.addCommands(
                getShootFarToFarFlowerIntakeToScanCommand(),
                getShootCommand());                                  // cycle 2: far flower
        return auto;
    }
}
