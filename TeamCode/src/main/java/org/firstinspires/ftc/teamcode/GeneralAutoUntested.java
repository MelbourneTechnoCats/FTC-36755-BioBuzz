package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

// This auto is the same as GeneralAuto except after garden, we don't go back to close shoot position
// because we're pretty confident we'll get the first tip from the preload. We will instead go from
// garden to the farshoot position.
@Autonomous
public class GeneralAutoUntested extends GeneralAuto {

    @Override
    protected Command gardenToShoot() {
        Path garden2ShootFarPath = Paths.curve(gardenPose, shootPoseCloseToFarFlowerIntakeMidPose2, shootPoseFar)
                .linear(gardenPose, shootPoseFar);
        return new SequentialCommandGroup(
                new FollowPathCommand(follower, garden2ShootFarPath),
                scanAndShoot(true)
        );
    }
}
