package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.DeferredCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.commands.FlowerIntakeCommand;
import org.firstinspires.ftc.teamcode.commands.IntakeCommand;
import org.firstinspires.ftc.teamcode.commands.ShootCommand;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerIntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.GateSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;

import java.util.List;

@Autonomous
public class StayFarAuto extends CommandOpMode {

    private GamepadEx driverGamepad;

    private Follower follower;
    private FlywheelSubsystem flywheel;
    private IntakeSubsystem intake;
    private TransferSubsystem transfer;
    private GateSubsystem gate;

    private FlowerIntakeSubsystem flowerIntake;

    private LimelightSubsystem limelight;

    private Pose startingPose = new Pose(
            60, 132, Math.toRadians(270)
    );





    private Pose shootPoseFar = new Pose(
            60, 144 - 23, Math.toRadians(90)
    );

    private Pose shootFarToParkMidPose = new Pose(
            36, 110, 0 // control point heading is disregarded anyway
    );



    private Pose farFlowerIntakePose = new Pose(
            48, 144 - 19, Math.toRadians(90)
    );




    private Path shootPath;
    private Path parkPathTip;

    private Path shootFarToFarFlowerIntakePath;

    private Path farFlowerToScanPath;

    private static final long SHOOT_TIME = 1000;
    private static final long MAX_SHOOT_TIME = 5000;

    private static final double INTAKE_POWER = 1;

    private static final long INTAKE_MAX_TIME = 5000;

    // How long to wait after moving away from a flower before we lift-up the flower extractor.
    // This is to avoid lifting while we're still under the flower. Assume 500ms is enough?
    private static final long FLOWER_LIFT_DELAY = 500;


    private static final boolean LIMELIGHT_FALLBACK_TAG_VISIBILITY = true; // only used if Limelight is dead

    // When the timer reaches this time, the robot will drive to park regardless of what it is doing
    private static final double PARK_TIME_SECONDS = 27;

    private final ElapsedTime autoTimer = new ElapsedTime();

    private boolean parked = false;

    private Pose parkPose;



    private List<Integer> farTagIds;

    private void setStartingPose() {
        follower.setPose(startingPose);
        RobotState.updateRobotPose(startingPose); // initialise robot pose to starting pose from auto - in case we do not proceed with starting
    }

    @Override
    public void initialize() {
        reset();

        driverGamepad = new GamepadEx(gamepad1);

        follower = Constants.createFollower(hardwareMap);
        setStartingPose();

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
            limelight = new LimelightSubsystem(hardwareMap);
            register(limelight);
        } catch (Exception e) {

        }

        try {
            flowerIntake = new FlowerIntakeSubsystem(hardwareMap);
            register(flowerIntake);
        } catch (Exception e) {

        }

        shootPath = Paths.line(startingPose, shootPoseFar).linear(startingPose, shootPoseFar);
        shootFarToFarFlowerIntakePath = Paths.line(shootPoseFar, farFlowerIntakePose).linear(shootPoseFar, farFlowerIntakePose);
        farFlowerToScanPath = Paths.line(farFlowerIntakePose, shootPoseFar).linear(farFlowerIntakePose, shootPoseFar);



    }

    private Alliance alliance = Alliance.BLUE;

    private ParkSide parkSide = ParkSide.CLOSE;

    private int cycles = 1;

    @Override
    public void initialize_loop() {
        // TODO: things to run after initialize(), while the robot is still in Init (think auto config)
        // NOTE: if we're doing auto config here then we'll have to store it in a class member to pass it to preRun()

        telemetry.addData("Shooter is present", flywheel != null);
        telemetry.addData("Intake is present", intake != null);
        telemetry.addData("Limelight is present", limelight != null);

        driverGamepad.readButtons();

        if (driverGamepad.wasJustPressed(GamepadKeys.Button.CIRCLE)) {

            alliance = (alliance == Alliance.BLUE) ? Alliance.RED : Alliance.BLUE;
        }

        if (driverGamepad.wasJustPressed(GamepadKeys.Button.TRIANGLE)) {

            parkSide = (parkSide == ParkSide.CLOSE) ? ParkSide.FAR : ParkSide.CLOSE;
        }

        if (driverGamepad.wasJustPressed(GamepadKeys.Button.SQUARE)) {
           cycles = (cycles % 2) + 1;
        }

        telemetry.addData("Alliance is (Press Circle to switch)", alliance);
        telemetry.addData("Park-side is (Press Triangle to switch)", parkSide);
        telemetry.addData("Total Cycles is (Press Square to switch)", cycles);

        telemetry.update();

    }

    private boolean isTagVisible(List<Integer> ids) {
        if (limelight == null)
            return LIMELIGHT_FALLBACK_TAG_VISIBILITY;
        else
            return limelight.isTagVisible(ids);
    }

    private Command getShootCommand() {
        return new ParallelRaceGroup(
                new ShootCommand(flywheel, transfer, gate, RobotConstants.SHOOT_SPEED_CLOSE),
                new WaitUntilCommand(flywheel::isTargetVelocityReached).andThen(new WaitCommand(SHOOT_TIME)),
                new WaitCommand(MAX_SHOOT_TIME)
        );
    }

    private Command flowerIntakeCycle(Path toFlowerPath, Path leaveFlowerPath) {
        return new ParallelCommandGroup(
                new SequentialCommandGroup(
                        new ParallelCommandGroup(
                                new FollowPathCommand(follower, toFlowerPath),
                                new IntakeCommand(intake, transfer, INTAKE_POWER)
                        ).withTimeout(INTAKE_MAX_TIME),
                        new FollowPathCommand(follower, leaveFlowerPath)
                ),
                // Flower intake only stays down for INTAKE_MAX_TIME + FLOWER_LIFT_DELAY seconds so
                // we only keep it down during intake and lift it up as we start driving
                new FlowerIntakeCommand(flowerIntake).withTimeout(INTAKE_MAX_TIME + FLOWER_LIFT_DELAY)
        );
    }

    private Command getShootFarToFarFlowerIntakeToScanCommand() {
        return flowerIntakeCycle(shootFarToFarFlowerIntakePath, farFlowerToScanPath);
    }







    private Command park() {
        return new FollowPathCommand(follower, parkPathTip);
    }

    private Command parkFromCurrentPose() {
        return new DeferredCommand(() -> {
            Pose currentPose = follower.pose();
            Path path = Paths.line(currentPose, parkPose).linear(currentPose, parkPose);
            return new FollowPathCommand(follower, path);
        }, null);
    }


    @Override
        public void preRun () {
            // NOTE: this is run the moment Play is pressed
            setStartingPose();


             farTagIds = (alliance == Alliance.BLUE) ? LimelightSubsystem.BLUE_FAR_IDS : LimelightSubsystem.RED_FAR_IDS;



            parkPose = (parkSide == ParkSide.CLOSE) ? new Pose(13, 96, 0) : new Pose(13, 120, 0);
            parkPathTip = Paths.curve(shootPoseFar, shootFarToParkMidPose, parkPose).linear(shootPoseFar, parkPose);

        SequentialCommandGroup auto = new SequentialCommandGroup(
                new WaitUntilCommand(
                        () -> isTagVisible(farTagIds)),
                new FollowPathCommand(follower, shootPath, true),
                getShootCommand()                                   // cycle 1: preload
        );
        if (cycles >= 2) auto.addCommands(
                getShootFarToFarFlowerIntakeToScanCommand()
        ); // cycle 2: Far flower Intake

        auto.addCommands(park(), new InstantCommand(() -> parked = true));


        // Start parking from current post if timer has exceeded PARK_TIME_SECONDS
        parked = false;
        autoTimer.reset();
        schedule(new SequentialCommandGroup(
                new ParallelRaceGroup(
                        auto,
                        new WaitUntilCommand(() -> autoTimer.seconds() >= PARK_TIME_SECONDS)
                ),
                new ConditionalCommand(new InstantCommand(), parkFromCurrentPose(), () -> parked)
        ));
    }

    @Override
    public void run () {
        super.run();

        follower.update(); // REQUIRED FOR DRIVETRAIN TO RUN!!!!

        // publish robot position data
        Pose pose = follower.pose();
        telemetry.addData("Pose", "heading: %.2f deg, X: %.2f in, Y: %.2f in", Math.toDegrees(pose.heading()), pose.x(), pose.y());
        RobotState.updateRobotPose(pose);

        telemetry.addData("Tag visible", limelight.isTagVisible((alliance == Alliance.BLUE) ? LimelightSubsystem.BLUE_CLOSE_IDS : LimelightSubsystem.RED_CLOSE_IDS));

        telemetry.update();
    }
}