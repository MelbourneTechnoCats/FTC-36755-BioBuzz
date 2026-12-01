package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.commands.FeedCommand;
import org.firstinspires.ftc.teamcode.commands.FlowerIntakeCommand;
import org.firstinspires.ftc.teamcode.commands.FlywheelCommand;
import org.firstinspires.ftc.teamcode.commands.IntakeCommand;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerIntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.GateSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;

import java.util.List;

@Autonomous
public class GeneralAuto extends CommandOpMode {

    private GamepadEx driverGamepad;

    private Follower follower;
    private FlywheelSubsystem flywheel;
    private IntakeSubsystem intake;
    private GateSubsystem gate;

    private FlowerIntakeSubsystem flowerIntake;

    private LimelightSubsystem limelight;

    private Pose startingPose = new Pose(
            60, 12, Math.toRadians(270)
    );

    private Pose shootPoseClose = new Pose(
            60, 30, Math.toRadians(90 + 180)
    );

    private Pose intakeMidPose = new Pose(
            11, 64, Math.toRadians(90 + 180)
    );

    private Pose intakePose = new Pose(
            11, 13, Math.toRadians(270)
    );


    private Pose shootPoseClosetoShootPoseFarMidPose = new Pose(
            -18, 60, 0
    );


    private Pose shootPoseFar = new Pose(
            60, 144 - 30 + 5, Math.toRadians(90)
    );

    private Pose shootFarToParkMidPose = new Pose(
            36, 110, 0 // control point heading is disregarded anyway
    );

    private Pose shootCloseToParkMidPose = new Pose(
            10, 48, 0 // control point heading is disregarded anyway
    );

    private Pose shootCloseToParkFarMidPose2 = new Pose(
            36, 119, 0
    );

    private Pose farFlowerIntakePose = new Pose(
            48, 131, Math.toRadians(90)
    );

    private Pose shootPoseFarToCloseFlowerIntakeMidPose1 = new Pose(
            6, 84, Math.toRadians(180)
    );

    private Pose shootPoseFarToCloseFlowerIntakeMidPose2 = new Pose(
            48, 48, Math.toRadians(180)
    );

    private Pose shootPoseCloseToFarFlowerIntakeMidPose1 = new Pose(
            -12, 36, Math.toRadians(90)
    );

    private Pose shootPoseCloseToFarFlowerIntakeMidPose2 = new Pose(
            48, 120, Math.toRadians(90)
    );

    private Pose closeFlowerIntakePose = new Pose(
            11, 48, Math.toRadians(180)
    );

    private Path shootPath;

    private Path intakePath;

    private Path shootCloseToShootFarPath;

    private Path parkPathTip;

    private Path parkPathNoTip;

    private Path gardenToScanPath;

    private Path shootFarToFarFlowerIntakePath;

    private Path farFlowerToScanPath;

    private Path shootFarToShootClosePath;

    private Path shootCloseToCloseFlowerIntakePath;

    private Path shootFarToCloseFlowerIntakePath;

    private Path shootCloseToFarFlowerIntakePath;

    private Path closeFlowerToShootClosePath;


    private static final long SHOOT_TIME = 6000;

    private static final double INTAKE_POWER = 1;

    private static final long INTAKE_MAX_TIME = 5000;

    private static final long TAG_WAIT_TIME = 1000;

    private static final boolean LIMELIGHT_FALLBACK_TAG_VISIBILITY = true; // only used if Limelight is dead

    @Override
    public void initialize() {
        reset();

        driverGamepad = new GamepadEx(gamepad1);

        follower = Constants.createFollower(hardwareMap);
        follower.setPose(startingPose);
        RobotState.updateRobotPose(startingPose); // initialise robot pose to starting pose from auto - in case we do not proceed with starting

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
            limelight = new LimelightSubsystem(hardwareMap);
            register(limelight);
        } catch (Exception e) {

        }

        try {
            flowerIntake = new FlowerIntakeSubsystem(hardwareMap);
            register(flowerIntake);
        } catch (Exception e) {

        }

        shootPath = Paths.line(startingPose, shootPoseClose).linear(startingPose, shootPoseClose);
        intakePath = Paths.curve(shootPoseClose, intakeMidPose, intakePose).linear(shootPoseClose, intakePose);
        gardenToScanPath = Paths.line(intakePose, shootPoseClose).linear(intakePose, shootPoseClose);
        shootCloseToShootFarPath = Paths.curve(shootPoseClose, shootPoseClosetoShootPoseFarMidPose, shootPoseFar).linear(shootPoseClose, shootPoseFar);
        shootFarToFarFlowerIntakePath = Paths.line(shootPoseFar, farFlowerIntakePose).linear(shootPoseFar, farFlowerIntakePose);
        farFlowerToScanPath = Paths.line(farFlowerIntakePose, shootPoseFar).linear(farFlowerIntakePose, shootPoseFar);
        shootFarToCloseFlowerIntakePath = Paths.curve(shootPoseFar, shootPoseFarToCloseFlowerIntakeMidPose1, shootPoseFarToCloseFlowerIntakeMidPose2, closeFlowerIntakePose)
                .linear(shootPoseFar, closeFlowerIntakePose);
        shootCloseToFarFlowerIntakePath = Paths.curve(shootPoseClose, shootPoseCloseToFarFlowerIntakeMidPose1, shootPoseCloseToFarFlowerIntakeMidPose2, farFlowerIntakePose)
                .linear(shootPoseClose, farFlowerIntakePose);
        shootFarToShootClosePath = Paths.curve(shootPoseFar, shootPoseClosetoShootPoseFarMidPose, shootPoseClose).linear(shootPoseFar, shootPoseClose);
        shootCloseToCloseFlowerIntakePath = Paths.line(shootPoseClose, closeFlowerIntakePose).linear(shootPoseClose, closeFlowerIntakePose);
        closeFlowerToShootClosePath = Paths.line(closeFlowerIntakePose, shootPoseClose).linear(closeFlowerIntakePose, shootPoseClose);


    }

    private Alliance alliance = Alliance.BLUE;

    private ParkSide parkSide = ParkSide.CLOSE;

    private Cycles cycles = Cycles.CYCLE1;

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
            switch (cycles) {
                case CYCLE1:
                    cycles = Cycles.CYCLE2;
                    break;
                case CYCLE2:
                    cycles = Cycles.CYCLE3;
                    break;
                case CYCLE3:
                    cycles = Cycles.CYCLE4;
                    break;
                case CYCLE4:
                    cycles = Cycles.CYCLE1;
                    break;
            }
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
        return new ParallelCommandGroup(
                new FlywheelCommand(flywheel, RobotConstants.SHOOT_SPEED_CLOSE),
                new WaitUntilCommand(flywheel::isTargetVelocityReached).andThen(new FeedCommand(gate))
        ).withTimeout(SHOOT_TIME);
    }

    private Command getShootFarToFarFlowerIntakeToScanCommand() {
        return new SequentialCommandGroup(
                new ParallelCommandGroup(
                        new FlowerIntakeCommand(flowerIntake, true),
                        new FollowPathCommand(follower, shootFarToFarFlowerIntakePath),
                        new IntakeCommand(intake, INTAKE_POWER)
                ).withTimeout(INTAKE_MAX_TIME),
                new FollowPathCommand(follower, farFlowerToScanPath),
                new FlowerIntakeCommand(flowerIntake, false)
        );
    }

    private Command getShootFarToCloseFlowerIntakeToShootCloseCommand() {
        return new SequentialCommandGroup(
                new ParallelCommandGroup(
                        new FlowerIntakeCommand(flowerIntake, true),
                        new FollowPathCommand(follower, shootFarToCloseFlowerIntakePath),
                        new IntakeCommand(intake, INTAKE_POWER)
                ).withTimeout(INTAKE_MAX_TIME),
                new FollowPathCommand(follower, closeFlowerToShootClosePath),
                new FlowerIntakeCommand(flowerIntake, false)
        );
    }

    private Command getShootCloseToCloseFlowerIntakeToShootCloseCommand() {
        return new SequentialCommandGroup(
                new ParallelCommandGroup(
                        new FlowerIntakeCommand(flowerIntake, true),
                        new FollowPathCommand(follower, shootCloseToCloseFlowerIntakePath),
                        new IntakeCommand(intake, INTAKE_POWER)
                ).withTimeout(INTAKE_MAX_TIME),
                new FollowPathCommand(follower, closeFlowerToShootClosePath),
                new FlowerIntakeCommand(flowerIntake, false)
        );
    }

    private Command getShootCloseToFarFlowerIntakeToShootFarCommand() {
        return new SequentialCommandGroup(
                new ParallelCommandGroup(
                        new FlowerIntakeCommand(flowerIntake, true),
                        new FollowPathCommand(follower, shootCloseToFarFlowerIntakePath),
                        new IntakeCommand(intake, INTAKE_POWER)
                ).withTimeout(INTAKE_MAX_TIME),
                new FollowPathCommand(follower, farFlowerToScanPath),
                new FlowerIntakeCommand(flowerIntake, false)
        );
    }


        @Override
        public void preRun () {
            // NOTE: this is run the moment Play is pressed

            Command gardenIntakeCommand =
                    new ParallelCommandGroup(
                            new FollowPathCommand(follower, intakePath, true),
                            new IntakeCommand(intake, INTAKE_POWER)
                    ).withTimeout(INTAKE_MAX_TIME);

            List<Integer> closeTagIds = (alliance == Alliance.BLUE) ? LimelightSubsystem.BLUE_CLOSE_IDS : LimelightSubsystem.RED_CLOSE_IDS;
            List<Integer> farTagIds = (alliance == Alliance.BLUE) ? LimelightSubsystem.BLUE_FAR_IDS : LimelightSubsystem.RED_FAR_IDS;

            Pose parkPose = (parkSide == ParkSide.CLOSE) ? new Pose(13, 96, 0) : new Pose(13, 120, 0);
            parkPathTip = Paths.curve(shootPoseFar, shootFarToParkMidPose, parkPose).linear(shootPoseFar, parkPose);
            if (parkSide == ParkSide.CLOSE) {
                parkPathNoTip = Paths.curve(shootPoseClose, shootCloseToParkMidPose, parkPose).linear(shootPoseClose, parkPose);
            } else {
                parkPathNoTip = Paths.curve(shootPoseClose, shootCloseToParkMidPose, shootCloseToParkFarMidPose2, parkPose).linear(shootPoseClose, parkPose);
            }


            schedule(new SequentialCommandGroup(
                    new FollowPathCommand(follower, shootPath, true),
                    getShootCommand(),
                    new ConditionalCommand(
                            new SequentialCommandGroup(
                                    new FollowPathCommand(follower, parkPathNoTip)
                            ),
                            new SequentialCommandGroup(
                                    gardenIntakeCommand,
                                    new FollowPathCommand(follower, gardenToScanPath),
                                    new WaitUntilCommand(
                                            () -> isTagVisible(closeTagIds)
                                    ).withTimeout(TAG_WAIT_TIME),
                                    new ConditionalCommand(
                                            new SequentialCommandGroup(
                                                    new FollowPathCommand(follower, shootCloseToShootFarPath),
                                                    getShootCommand(),
                                                    new ConditionalCommand(
                                                            new SequentialCommandGroup(
                                                                    new FollowPathCommand(follower, parkPathTip)
                                                            ),
                                                            new SequentialCommandGroup(
                                                                    getShootFarToFarFlowerIntakeToScanCommand(),
                                                                    new WaitUntilCommand(
                                                                            () -> isTagVisible(farTagIds)
                                                                    ).withTimeout(TAG_WAIT_TIME),
                                                                    new ConditionalCommand(
                                                                            new SequentialCommandGroup(
                                                                                    new FollowPathCommand(follower, shootFarToShootClosePath),
                                                                                    getShootCommand(),
                                                                                    new ConditionalCommand(
                                                                                            new SequentialCommandGroup(
                                                                                                    new FollowPathCommand(follower, parkPathNoTip)
                                                                                            ),
                                                                                            new SequentialCommandGroup(

                                                                                                    getShootCloseToCloseFlowerIntakeToShootCloseCommand(),
                                                                                                    getShootCommand(),
                                                                                                    new FollowPathCommand(follower, parkPathNoTip)
                                                                                            ), () -> cycles == Cycles.CYCLE3
                                                                                    )
                                                                            ),
                                                                            new SequentialCommandGroup(
                                                                                    getShootCommand(),
                                                                                    new ConditionalCommand(
                                                                                            new SequentialCommandGroup(
                                                                                                    new FollowPathCommand(follower, parkPathTip)
                                                                                            ),
                                                                                            new SequentialCommandGroup(

                                                                                                    getShootFarToCloseFlowerIntakeToShootCloseCommand(),
                                                                                                    new WaitUntilCommand(
                                                                                                            () -> isTagVisible(closeTagIds)
                                                                                                    ).withTimeout(TAG_WAIT_TIME),
                                                                                                    new ConditionalCommand(
                                                                                                            new SequentialCommandGroup(
                                                                                                                    new FollowPathCommand(follower, shootCloseToShootFarPath),
                                                                                                                    getShootCommand(),
                                                                                                                    new FollowPathCommand(follower, parkPathTip)
                                                                                                            ),
                                                                                                            new SequentialCommandGroup(
                                                                                                                    getShootCommand(),
                                                                                                                    new FollowPathCommand(follower, parkPathNoTip)
                                                                                                            ), () -> !isTagVisible(closeTagIds)
                                                                                                    )
                                                                                            ), () -> cycles == Cycles.CYCLE3
                                                                                    )

                                                                            ), () -> !isTagVisible(farTagIds)
                                                                    )
                                                            ), () -> cycles == Cycles.CYCLE2
                                                    )

                                            ),
                                            new SequentialCommandGroup(
                                                    getShootCommand(),
                                                    new ConditionalCommand(
                                                            new SequentialCommandGroup(
                                                                    new FollowPathCommand(follower, parkPathNoTip)
                                                            ),
                                                            new SequentialCommandGroup(
                                                                    getShootCloseToFarFlowerIntakeToShootFarCommand(),
                                                                    getShootCommand(),
                                                                    new ConditionalCommand(
                                                                            new SequentialCommandGroup(
                                                                                    new FollowPathCommand(follower, parkPathTip)
                                                                            ),
                                                                            new SequentialCommandGroup(
                                                                                    getShootFarToCloseFlowerIntakeToShootCloseCommand(),
                                                                                    new WaitUntilCommand(
                                                                                            () -> isTagVisible(farTagIds)
                                                                                    ).withTimeout(TAG_WAIT_TIME),
                                                                                    new ConditionalCommand(
                                                                                            new SequentialCommandGroup(
                                                                                                    new FollowPathCommand(follower, shootCloseToShootFarPath),
                                                                                                    getShootCommand(),
                                                                                                    new FollowPathCommand(follower, parkPathTip)
                                                                                            ),
                                                                                            new SequentialCommandGroup(
                                                                                                    getShootCommand(),
                                                                                                    new FollowPathCommand(follower, parkPathNoTip)
                                                                                            ), () -> !isTagVisible(farTagIds)
                                                                                    )
                                                                            ), () -> cycles == Cycles.CYCLE3
                                                                    )
                                                            ), () -> cycles == Cycles.CYCLE2
                                                    )


                                            ), () -> !isTagVisible(closeTagIds)
                                    )
                            ), () -> cycles == Cycles.CYCLE1
                    )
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
