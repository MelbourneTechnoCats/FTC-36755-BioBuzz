package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerIntakeSubsystem;

@Autonomous
public class ParkAutoTheseus extends CommandOpMode {

    private FlowerIntakeSubsystem flowerIntake;

    private Follower follower;

    private Pose startingPose = new Pose(
            12, 84, 0
    );

   private Pose parkPoseFar = new Pose(
           16, 125, 0
   );



    private Path parkPathFar;


    @Override
    public void initialize() {
        reset();

        flowerIntake = new FlowerIntakeSubsystem(hardwareMap);
        register(flowerIntake);

        follower = Constants.createFollower(hardwareMap);
        follower.setPose(startingPose);
        RobotState.updateRobotPose(startingPose); // initialise robot pose to starting pose from auto - in case we do not proceed with starting

        parkPathFar = Paths.line(startingPose, parkPoseFar).linear(startingPose, parkPoseFar);
    }

    @Override
    public void initialize_loop() {
        // TODO: things to run after initialize(), while the robot is still in Init (think auto config)
        // NOTE: if we're doing auto config here then we'll have to store it in a class member to pass it to preRun()






    }

    @Override
    public void preRun() {
        // NOTE: this is run the moment Play is pressed






        schedule(new SequentialCommandGroup(
                new FollowPathCommand(follower, parkPathFar, true)


        ));
    }

    @Override
    public void run() {
        super.run();

        follower.update(); // REQUIRED FOR DRIVETRAIN TO RUN!!!!

        // publish robot position data
        Pose pose = follower.pose();
        telemetry.addData("Pose", "heading: %.2f deg, X: %.2f in, Y: %.2f in", Math.toDegrees(pose.heading()), pose.x(), pose.y());
        RobotState.updateRobotPose(pose);


        telemetry.update();
    }
}
