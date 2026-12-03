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
public class GeneralAuto extends CommandOpMode {

    private GamepadEx driverGamepad;

    protected Follower follower;
    private FlywheelSubsystem flywheel;
    private IntakeSubsystem intake;
    private TransferSubsystem transfer;
    private GateSubsystem gate;

    private FlowerIntakeSubsystem flowerIntake;

    private LimelightSubsystem limelight;

    protected Pose startingPose = new Pose(
            60, 12, Math.toRadians(270)
    );

    private Pose shootPoseClose = new Pose(
            60, 23, Math.toRadians(90 + 180)
    );

    private Pose intakeMidPose = new Pose(
            11, 64, Math.toRadians(90 + 180)
    );

    private Pose intakePose = new Pose(
            9, 13, Math.toRadians(270)
    );


    private Pose shootPoseClosetoShootPoseFarMidPose = new Pose(
            -18, 60, 0
    );


    protected Pose shootPoseFar = new Pose(
            60, 144 - 23, Math.toRadians(90)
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
            48, 144 - 19, Math.toRadians(90)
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
            19, 48, Math.toRadians(180)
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

    private static final long SHOOT_TIME = 1000;
    private static final long MAX_SHOOT_TIME = 5000;

    private static final double INTAKE_POWER = 1;

    private static final long INTAKE_MAX_TIME = 5000;

    // How long to wait after moving away from a flower before we lift-up the flower extractor.
    // This is to avoid lifting while we're still under the flower. Assume 500ms is enough?
    private static final long FLOWER_LIFT_DELAY = 500;

    private static final long TAG_WAIT_TIME = 1000;

    private static final boolean LIMELIGHT_FALLBACK_TAG_VISIBILITY = true; // only used if Limelight is dead

    // When the timer reaches this time, the robot will drive to park regardless of what it is doing
    private static final double PARK_TIME_SECONDS = 27;

    private final ElapsedTime autoTimer = new ElapsedTime();

    private boolean parked = false;

    private Pose parkPose;

    protected boolean atFar = false;

    protected List<Integer> closeTagIds, farTagIds;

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

    protected int cycles = 1;

    // Highest cycle count selectable with Square during init
    protected int maxCycles = 4;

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
           cycles = (cycles % maxCycles) + 1;
        }

        telemetry.addData("Alliance is (Press Circle to switch)", alliance);
        telemetry.addData("Park-side is (Press Triangle to switch)", parkSide);
        telemetry.addData("Total Cycles is (Press Square to switch)", cycles);

        handleExtraConfig(driverGamepad);

        telemetry.update();

    }

    // Hook for subclasses to add their own buttons and telemetry.
    protected void handleExtraConfig(GamepadEx gamepad) {
    }

    protected boolean isTagVisible(List<Integer> ids) {
        if (limelight == null)
            return LIMELIGHT_FALLBACK_TAG_VISIBILITY;
        else
            return limelight.isTagVisible(ids);
    }

    protected Command getShootCommand() {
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

    private Command getShootFarToCloseFlowerIntakeToShootCloseCommand() {
        return flowerIntakeCycle(shootFarToCloseFlowerIntakePath, closeFlowerToShootClosePath);
    }

    private Command getShootCloseToCloseFlowerIntakeToShootCloseCommand() {
        return flowerIntakeCycle(shootCloseToCloseFlowerIntakePath, closeFlowerToShootClosePath);
    }

    private Command getShootCloseToFarFlowerIntakeToShootFarCommand() {
        return flowerIntakeCycle(shootCloseToFarFlowerIntakePath, farFlowerToScanPath);
    }

    private Command switchSides() {
        return new SequentialCommandGroup(
                new ConditionalCommand(
                        new FollowPathCommand(follower, shootFarToShootClosePath),
                        new FollowPathCommand(follower, shootCloseToShootFarPath),
                        () -> atFar),
                new InstantCommand(() -> atFar = !atFar)
        );
    }

    private Command scanAndShoot(boolean arrivedAtFar) {
        List<Integer> tags = arrivedAtFar ? farTagIds : closeTagIds;
        return new SequentialCommandGroup(
                new InstantCommand(() -> atFar = arrivedAtFar),
                new WaitUntilCommand(() -> isTagVisible(tags)).withTimeout(TAG_WAIT_TIME),
                new ConditionalCommand(switchSides(), new InstantCommand(), () -> !isTagVisible(tags)),
                getShootCommand()
        );
    }

    protected Command farFlowerCycle() {      // ends at shootPoseFar
        return new SequentialCommandGroup(
                new ConditionalCommand(
                        getShootFarToFarFlowerIntakeToScanCommand(),
                        getShootCloseToFarFlowerIntakeToShootFarCommand(),
                        () -> atFar),
                scanAndShoot(true)
        );
    }

    private Command closeFlowerCycle() {    // ends at shootPoseClose
        return new SequentialCommandGroup(
                new ConditionalCommand(
                        getShootFarToCloseFlowerIntakeToShootCloseCommand(),
                        getShootCloseToCloseFlowerIntakeToShootCloseCommand(),
                        () -> atFar),
                scanAndShoot(false)
        );
    }

    private Command park() {
        return new ConditionalCommand(
                new FollowPathCommand(follower, parkPathTip),
                new FollowPathCommand(follower, parkPathNoTip),
                () -> atFar);
    }

    private Command parkFromCurrentPose() {
        return new DeferredCommand(() -> {
            Pose currentPose = follower.pose();
            Path path = Paths.line(currentPose, parkPose).linear(currentPose, parkPose);
            return new FollowPathCommand(follower, path);
        }, null);
    }


    // Builds the auto sequence (without parking).
    protected SequentialCommandGroup buildAuto() {
        Command gardenIntakeCommand =
                new ParallelCommandGroup(
                        new FollowPathCommand(follower, intakePath, true),
                        new IntakeCommand(intake, transfer, INTAKE_POWER)
                ).withTimeout(INTAKE_MAX_TIME);

        SequentialCommandGroup auto = new SequentialCommandGroup(
                new FollowPathCommand(follower, shootPath, true),
                getShootCommand()                                   // cycle 1: preload
        );
        if (cycles >= 2) auto.addCommands(gardenIntakeCommand,
                new FollowPathCommand(follower, gardenToScanPath),
                scanAndShoot(false)); // cycle 2: garden
        if (cycles >= 3) auto.addCommands(farFlowerCycle());   // cycle 3: far flower
        if (cycles >= 4) auto.addCommands(closeFlowerCycle()); // cycle 4: close flower
        return auto;
    }

    @Override
        public void preRun () {
            // NOTE: this is run the moment Play is pressed
            setStartingPose();

            closeTagIds = (alliance == Alliance.BLUE) ? LimelightSubsystem.BLUE_CLOSE_IDS : LimelightSubsystem.RED_CLOSE_IDS;
            farTagIds = (alliance == Alliance.BLUE) ? LimelightSubsystem.BLUE_FAR_IDS : LimelightSubsystem.RED_FAR_IDS;

            parkPose = (parkSide == ParkSide.CLOSE) ? new Pose(13, 96, 0) : new Pose(13, 120, 0);
            parkPathTip = Paths.curve(shootPoseFar, shootFarToParkMidPose, parkPose).linear(shootPoseFar, parkPose);
            if (parkSide == ParkSide.CLOSE) {
                parkPathNoTip = Paths.curve(shootPoseClose, shootCloseToParkMidPose, parkPose).linear(shootPoseClose, parkPose);
            } else {
                parkPathNoTip = Paths.curve(shootPoseClose, shootCloseToParkMidPose, shootCloseToParkFarMidPose2, parkPose).linear(shootPoseClose, parkPose);
            }

        SequentialCommandGroup auto = buildAuto();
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

        if (limelight != null) {
            telemetry.addData("Tag visible", limelight.isTagVisible(atFar ? farTagIds : closeTagIds));
        }
        telemetry.update();
    }
}