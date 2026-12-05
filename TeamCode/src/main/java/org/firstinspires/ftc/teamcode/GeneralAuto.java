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
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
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

    protected GamepadEx driverGamepad;

    protected Follower follower;
    protected FlywheelSubsystem flywheel;
    protected IntakeSubsystem intake;
    protected TransferSubsystem transfer;
    protected GateSubsystem gate;

    protected FlowerIntakeSubsystem flowerIntake;

    protected LimelightSubsystem limelight;

    protected Pose startingPose = new Pose(
            60, 12, Math.toRadians(270)
    );

    protected Pose shootPoseClose = new Pose(
            60, 23, Math.toRadians(90 + 180)
    );

    protected Pose shootPoseFar = new Pose(
            64, 144 - 23, Math.toRadians(90)
    );

    protected Pose gardenPose = new Pose(
            9, 13, Math.toRadians(270)
    );

    protected Pose gardenRunupPose = new Pose(
            9, 18, Math.toRadians(270)
    );

    protected Pose farFlowerPose = new Pose(
            55, 144 - 14, Math.toRadians(90)
    );

    protected Pose closeFlowerPose = new Pose(
            14, 52, Math.toRadians(180)
    );

    protected Pose parkPose;

    protected Pose gardenMidPose = new Pose(
            11, 64, Math.toRadians(90 + 180)
    );

    protected Pose shootPoseClosetoShootPoseFarMidPose = new Pose(
            -18, 60, 0
    );

    protected Pose shootFarToParkMidPose = new Pose(
            36, 110, 0 // control point heading is disregarded anyway
    );

    protected Pose shootCloseToParkMidPose = new Pose(
            10, 48, 0 // control point heading is disregarded anyway
    );

    protected Pose shootCloseToParkFarMidPose2 = new Pose(
            36, 119, 0
    );

    protected Pose shootPoseFarToCloseFlowerIntakeMidPose1 = new Pose(
            6, 84, Math.toRadians(180)
    );

    protected Pose shootPoseFarToCloseFlowerIntakeMidPose2 = new Pose(
            48, 48, Math.toRadians(180)
    );

    protected Pose shootPoseCloseToFarFlowerIntakeMidPose1 = new Pose(
            -12, 36, Math.toRadians(90)
    );

    protected Pose shootPoseCloseToFarFlowerIntakeMidPose2 = new Pose(
            48, 120, Math.toRadians(90)
    );

    protected Pose shootPoseFarToFarFlowerMidPose = new Pose(
            48, 120, Math.toRadians(90)
    );

    // Close paths
    protected Path start2ShootClosePath;
    protected Path shootClose2GardenPath;
    protected Path garden2ShootClosePath;
    protected Path shootClose2CloseFlowerPath;
    protected Path closeFlower2ShootClosePath;
    protected Path shootClose2ParkPath;
    protected Path shootClose2FarFlowerPath;

    protected Path garden2GardenRunupPath;
    protected Path gardenRunup2GardenPath;

    // Far paths
    protected Path shootFar2FarFlowerPath;
    protected Path farFlower2ShootFarPath;
    protected Path shootFar2ParkPath;
    protected Path shootFar2CloseFlowerPath;

    // Switch sides
    protected Path shootFarToShootClosePath;
    protected Path shootClose2ShootFarPath;

    // Time to wait for shooting to finish once flywheel is up to speed
    protected static final long SHOOT_TIME = 1300;

    // Timeout for shooting so we don't wait forever
    protected static final long MAX_SHOOT_TIME = 5000;

    protected static final double INTAKE_POWER = 1;

    protected static final long INTAKE_RUN_TIME = 2000; // running time for the intake after ending up at the spot
    protected static final long INTAKE_MAX_TIME = 4000; // maximum time spent doing intake - in case we end up bashing the perimeter

    // Max time to spend at the garden
    protected static final long GARDEN_INTAKE_MAX_TIME = 6000; // used to be 5000 - adjusted by Vinh to ensure we have enough time to roll the pollen in

    // Estimated time to move servo to exit position so we can leave flower without getting tangled
    protected static final long FLOWER_EXIT_DELAY = 200;

    // How long after exiting flower before we fully lift up the flower extractor
    protected static final long FLOWER_LIFT_DELAY = 500;

    protected static final long TAG_WAIT_TIME = 1000;

    protected static final boolean LIMELIGHT_FALLBACK_TAG_VISIBILITY = true; // only used if Limelight is dead

    // When the timer reaches this time, the robot will drive to park regardless of what it is doing
    protected static final double PARK_TIME_SECONDS = 27;

    protected final ElapsedTime autoTimer = new ElapsedTime();

    protected boolean parked = false;


    protected boolean atFar = false;

    protected List<Integer> closeTagIds, farTagIds;

    protected void setStartingPose() {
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

        start2ShootClosePath = Paths.line(startingPose, shootPoseClose).linear(startingPose, shootPoseClose);
        shootClose2GardenPath = Paths.curve(shootPoseClose, gardenMidPose, gardenPose).linear(shootPoseClose, gardenPose);
        garden2ShootClosePath = Paths.line(gardenPose, shootPoseClose).linear(gardenPose, shootPoseClose);
        shootClose2ShootFarPath = Paths.curve(shootPoseClose, shootPoseClosetoShootPoseFarMidPose, shootPoseFar).linear(shootPoseClose, shootPoseFar);
        shootFar2FarFlowerPath = Paths.curve(shootPoseFar, shootPoseFarToFarFlowerMidPose, farFlowerPose).linear(shootPoseFar, farFlowerPose);
        farFlower2ShootFarPath = Paths.line(farFlowerPose, shootPoseFar).linear(farFlowerPose, shootPoseFar);
        shootFar2CloseFlowerPath = Paths.curve(shootPoseFar, shootPoseFarToCloseFlowerIntakeMidPose1, shootPoseFarToCloseFlowerIntakeMidPose2, closeFlowerPose)
                .linear(shootPoseFar, closeFlowerPose);
        shootClose2FarFlowerPath = Paths.curve(shootPoseClose, shootPoseCloseToFarFlowerIntakeMidPose1, shootPoseCloseToFarFlowerIntakeMidPose2, farFlowerPose)
                .linear(shootPoseClose, farFlowerPose);
        shootFarToShootClosePath = Paths.curve(shootPoseFar, shootPoseClosetoShootPoseFarMidPose, shootPoseClose).linear(shootPoseFar, shootPoseClose);
        shootClose2CloseFlowerPath = Paths.line(shootPoseClose, closeFlowerPose).linear(shootPoseClose, closeFlowerPose);
        closeFlower2ShootClosePath = Paths.line(closeFlowerPose, shootPoseClose).linear(closeFlowerPose, shootPoseClose);
        garden2GardenRunupPath = Paths.line(gardenPose, gardenRunupPose).linear(gardenPose, gardenRunupPose);
        gardenRunup2GardenPath = Paths.line(gardenRunupPose, gardenPose).linear(gardenRunupPose, gardenPose);
    }

    protected Alliance alliance = Alliance.BLUE;
    protected ParkSide parkSide = ParkSide.CLOSE;

    protected int cycles = 4;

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

    protected Command flowerIntakeCycle(Path toFlowerPath, Path leaveFlowerPath, long maxIntakeTime) {
        return new SequentialCommandGroup(
                new ParallelDeadlineGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, toFlowerPath),
                                new WaitCommand(INTAKE_RUN_TIME)
                        ),
                        new FlowerIntakeCommand(flowerIntake, true),
                        new IntakeCommand(intake, transfer, INTAKE_POWER)
                ).withTimeout(maxIntakeTime),
                spinUpFlywheel(),
                leaveFlower(new FollowPathCommand(follower, leaveFlowerPath))
        );
    }

    protected Command flowerIntakeCycle(Path toFlowerPath, Path leaveFlowerPath) {
        return flowerIntakeCycle(toFlowerPath, leaveFlowerPath, INTAKE_MAX_TIME);
    }

    // Start the flywheel on the way to a shooting spot so we can shoot sooner
    protected Command spinUpFlywheel() {
        return new InstantCommand(() -> {
            if (flywheel != null) flywheel.run(RobotConstants.SHOOT_SPEED_CLOSE);
        }, flywheel);
    }

    // The flower extractor can get stuck around the flower. If it's down, give it FLOWER_EXIT_DELAY
    // to be lifted slightly before driving away from the flower. Lift the extractor fully
    // FLOWER_LIFT_DELAY after we start driving away
    protected Command leaveFlower(Command driveAway) {
        return new SequentialCommandGroup(
                new ConditionalCommand(
                        new SequentialCommandGroup(
                                new InstantCommand(() -> flowerIntake.exitFlower(), flowerIntake),
                                new WaitCommand(FLOWER_EXIT_DELAY)
                        ),
                        new InstantCommand(),
                        () -> flowerIntake != null && flowerIntake.isDown()),
                new ParallelCommandGroup(
                        driveAway,
                        new WaitCommand(FLOWER_LIFT_DELAY)
                                .andThen(new FlowerIntakeCommand(flowerIntake, false))
                )
        );
    }

    protected Command getShootFarToFarFlowerIntakeToScanCommand() {
        return flowerIntakeCycle(shootFar2FarFlowerPath, farFlower2ShootFarPath);
    }

    protected Command getShootFarToCloseFlowerIntakeToShootCloseCommand() {
        return flowerIntakeCycle(shootFar2CloseFlowerPath, closeFlower2ShootClosePath);
    }

    protected Command getShootCloseToCloseFlowerIntakeToShootCloseCommand() {
        return flowerIntakeCycle(shootClose2CloseFlowerPath, closeFlower2ShootClosePath);
    }

    protected Command getShootCloseToFarFlowerIntakeToShootFarCommand() {
        return flowerIntakeCycle(shootClose2FarFlowerPath, farFlower2ShootFarPath);
    }

    protected Command switchSides() {
        return new SequentialCommandGroup(
                new ConditionalCommand(
                        new FollowPathCommand(follower, shootFarToShootClosePath),
                        new FollowPathCommand(follower, shootClose2ShootFarPath),
                        () -> atFar),
                new InstantCommand(() -> atFar = !atFar)
        );
    }

    protected Command scanAndShoot(boolean arrivedAtFar) {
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

    protected Command closeFlowerCycle() {    // ends at shootPoseClose
        return new SequentialCommandGroup(
                new ConditionalCommand(
                        getShootFarToCloseFlowerIntakeToShootCloseCommand(),
                        getShootCloseToCloseFlowerIntakeToShootCloseCommand(),
                        () -> atFar),
                scanAndShoot(false)
        );
    }

    protected Command park() {
        return new ConditionalCommand(
                new FollowPathCommand(follower, shootFar2ParkPath),
                new FollowPathCommand(follower, shootClose2ParkPath),
                () -> atFar);
    }

    protected Path closeParkPath(Pose from) {
        if (parkSide == ParkSide.CLOSE) {
            return Paths.curve(from, shootCloseToParkMidPose, parkPose).linear(from, parkPose);
        } else {
            return Paths.curve(from, shootCloseToParkMidPose, shootCloseToParkFarMidPose2, parkPose).linear(from, parkPose);
        }
    }

    protected Command parkFromCurrentPose() {
        return new DeferredCommand(() -> {
            Pose currentPose = follower.pose();
            Path path = (currentPose.y() < shootCloseToParkMidPose.y())
                    ? closeParkPath(currentPose)
                    : Paths.line(currentPose, parkPose).linear(currentPose, parkPose);
            return new FollowPathCommand(follower, path);
        }, null);
    }


    protected Command gardenToShoot() {
        return new SequentialCommandGroup(
                new FollowPathCommand(follower, garden2ShootClosePath),
                scanAndShoot(false)
        );
    }

    // Builds the auto sequence (without parking).
    protected SequentialCommandGroup buildAuto() {
        // Drive to the garden and rock back and forth once while intaking. The intake runs until
        // the moves finish (or GARDEN_INTAKE_MAX_TIME, as a safety limit).
        Command gardenIntakeCommand =
                new ParallelDeadlineGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, shootClose2GardenPath, true),
                                new FollowPathCommand(follower, garden2GardenRunupPath, true),
                                new FollowPathCommand(follower, gardenRunup2GardenPath, true),
                                new FollowPathCommand(follower, garden2GardenRunupPath, true),
//                                new FollowPathCommand(follower, gardenRunup2GardenPath, true),
//                                new FollowPathCommand(follower, garden2GardenRunupPath, true),
                                new FollowPathCommand(follower, gardenRunup2GardenPath, true)
                        ),
                        new IntakeCommand(intake, transfer, INTAKE_POWER)
                ).withTimeout(GARDEN_INTAKE_MAX_TIME);

        SequentialCommandGroup auto = new SequentialCommandGroup(
                spinUpFlywheel(),
                new FollowPathCommand(follower, start2ShootClosePath, true),
                getShootCommand()                                   // cycle 1: preload
        );
        if (cycles >= 2) auto.addCommands(gardenIntakeCommand, spinUpFlywheel(), gardenToShoot()); // cycle 2: garden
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

            parkPose = (parkSide == ParkSide.CLOSE) ? new Pose(16, 96, 0) : new Pose(16, 120, 0);
            shootFar2ParkPath = Paths.curve(shootPoseFar, shootFarToParkMidPose, parkPose).linear(shootPoseFar, parkPose);
            shootClose2ParkPath = closeParkPath(shootPoseClose);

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
                new ConditionalCommand(
                        new InstantCommand(),
                        // Out of time: we may be at a flower, so leave it safely and drive to park
                        new SequentialCommandGroup(
                                new InstantCommand(() -> { if (flywheel != null) flywheel.run(0); }),
                                leaveFlower(parkFromCurrentPose())
                        ),
                        () -> parked)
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