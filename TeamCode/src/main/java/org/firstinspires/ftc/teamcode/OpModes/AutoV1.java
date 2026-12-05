package org.firstinspires.ftc.teamcode.OpModes;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Base.Auto.AutoCommand;
import org.firstinspires.ftc.teamcode.Base.Auto.AutoCommandRepository;
import org.firstinspires.ftc.teamcode.Base.Auto.AutoCommandType;
import org.firstinspires.ftc.teamcode.Base.Auto.AutoParkPosition;
import org.firstinspires.ftc.teamcode.Base.Auto.AutoProgram;
import org.firstinspires.ftc.teamcode.Base.Auto.AutoRunSide;
import org.firstinspires.ftc.teamcode.Base.Auto.AutoScorePosition;
import org.firstinspires.ftc.teamcode.Base.Policy.ShooterControlPolicy;
import org.firstinspires.ftc.teamcode.Base.Field.LocalFlowerLocation;
import org.firstinspires.ftc.teamcode.Base.Field.LocalHiveLocation;
import org.firstinspires.ftc.teamcode.Base.Misc.Alliance;
import org.firstinspires.ftc.teamcode.Base.Parameters;
import org.firstinspires.ftc.teamcode.Base.RobotManager;
import org.firstinspires.ftc.teamcode.Base.StaticStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

@Autonomous(name = "Auto V1", group = "0", preselectTeleOp = "0: Main Teleop")
public class AutoV1 extends LinearOpMode {
    private RobotManager robot = new RobotManager();
    private List<AutoProgram> allPrograms = new ArrayList<>();
    private AutoProgram selectedProgram;
    private ElapsedTime autoTimer = new ElapsedTime();
    private int selectedProgramIndex;
    private boolean controlsLocked = false;
    private AutoParkPosition parkPosition;

    @Override
    public void runOpMode() {
        robot.initialize(this);
        robot.setShooterControlPolicy(ShooterControlPolicy.AUTOMATIC_DYNAMIC);
        robot.disableSubsystems();

        Constants.foresightConfig.maxPathSpeed.set(1.0);
        Constants.foresightConfig.maxDecelerationScale.set(ForesightConfig.Constraint.NONE);

        registerPrograms();
        int numberOfPrograms = allPrograms.size();

        selectedProgramIndex = 0;
        updateProgram();

        robot.calibrateIMU();
        robot.sleep(500);
        robot.setPose(getStartPose());

        while (opModeInInit()) {
            if (gamepad1.rightBumperWasPressed() || gamepad2.rightBumperWasPressed()) {
                controlsLocked = !controlsLocked;
            }

            // do not wrap in !controlsLocked because these ...WasPressed() methods
            // need to run to clear edge detection
            if ((gamepad1.dpadUpWasPressed() || gamepad2.dpadUpWasPressed()) && !controlsLocked) {
                selectedProgramIndex++;

                if (selectedProgramIndex == numberOfPrograms) {
                    selectedProgramIndex = 0;
                }

                updateProgram();
            } else if ((gamepad1.dpadDownWasPressed() || gamepad2.dpadDownWasPressed()) && !controlsLocked) {
                selectedProgramIndex--;

                if (selectedProgramIndex < 0) {
                    selectedProgramIndex = numberOfPrograms - 1;
                }

                updateProgram();
            } else if ((gamepad1.bWasPressed() || gamepad2.bWasPressed()) && !controlsLocked) {
                if (parkPosition == AutoParkPosition.UPPER) {
                    parkPosition = AutoParkPosition.LOWER;
                } else {
                    parkPosition = AutoParkPosition.UPPER;
                }
            }

//            if ((gamepad1.leftBumperWasPressed() || gamepad2.leftBumperWasPressed()) && !controlsLocked) {
//                robot.switchAlliance();
//                robot.setPose(getStartPose());
//            }

            if (controlsLocked) {
//                robot.setStatusLight(LEDColor.GREEN);

                telemetry.addLine("Controls are locked.");
                telemetry.addLine("Press 'Right Bumper' on any gamepad to unlock controls.");
            } else {
//                robot.setStatusLight(LEDColor.RED);

                telemetry.addLine("!!! CONTROLS ARE UNLOCKED !!!");
                telemetry.addLine("Press 'Right Bumper' on any gamepad to lock the controls.");
            }

            if (!Constants.IsLocalizationReady()) {
                telemetry.addLine();
                telemetry.addLine("!!! LOCALIZATION NOT READY !!!");
            }

            Pose robotPose = robot.getPose();

            telemetry.addLine();
            telemetry.addData("Selected Program", selectedProgram.getName());
            telemetry.addLine();
            telemetry.addData("Selected Park Position", parkPosition);
            telemetry.addLine();
            telemetry.addLine("Commands:");
            telemetry.addLine();

            for (final AutoCommand command : selectedProgram.getCommands()) {
                telemetry.addLine(command.getLabel());
            }

            telemetry.addLine();
            telemetry.addData("X", robotPose.x());
            telemetry.addData("Y", robotPose.y());
            telemetry.addData("Heading", robotPose.heading());

            telemetry.update();

            robot.update();
        }

        waitForStart();

        autoTimer.reset();
        robot.enableSubsystems();

        for (final AutoCommand command : selectedProgram.getCommands()) {
            if (command != null && command.getType() == AutoCommandType.PARK) {
                ((AutoCommandRepository.ParkCommand) command).setParkPosition(parkPosition);
                break;
            }
        }

        selectedProgram.execute(getStartPose());

        StaticStorage.autoTime = autoTimer.time(TimeUnit.MILLISECONDS);

        telemetry.addData("Auto Time: ", StaticStorage.autoTime);
        telemetry.update();

        while (opModeIsActive()) {
            robot.update();
        }
    }

    private void updateProgram() {
        selectedProgram = allPrograms.get(selectedProgramIndex);

        robot.setPose(getStartPose());

        for (final AutoCommand command : selectedProgram.getCommands()) {
            if (command != null && command.getType() == AutoCommandType.PARK) {
                parkPosition = ((AutoCommandRepository.ParkCommand) command).getParkPosition();
                break;
            }
        }
    }

    private Pose getStartPose() {
        AutoRunSide runSide = selectedProgram.getRunSide();

        if (runSide == AutoRunSide.GOAL) {
            if (robot.getAlliance() == Alliance.RED) {
                return Parameters.GOAL_RED_AUTO_START;
            } else {
                return Parameters.GOAL_BLUE_AUTO_START;
            }
        } else if (runSide == AutoRunSide.FLOWER) {
            if (robot.getAlliance() == Alliance.RED) {
                return Parameters.FLOWER_RED_AUTO_START;
            } else {
                return Parameters.FLOWER_BLUE_AUTO_START;
            }
        }

        return Pose.zero();
    }

    private void registerPrograms() {
        allPrograms.add(
                new AutoProgram(robot, "Goal Side: 2 Tip Safe")
                        .setRunSide(AutoRunSide.GOAL)
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.WALL, LocalHiveLocation.LOWER))
                        .addCommand(new AutoCommandRepository.WallIntakeCommand())
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.FLOWER, LocalHiveLocation.UPPER))
                        .addCommand(new AutoCommandRepository.FlowerIntakeCommand(LocalFlowerLocation.UPPER))
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.LEFT, LocalHiveLocation.UPPER))
                        .addCommand(new AutoCommandRepository.FlowerIntakeCommand(LocalFlowerLocation.WALL))
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.LEFT, LocalHiveLocation.UPPER))
                        .addCommand(new AutoCommandRepository.ParkCommand(AutoParkPosition.LOWER))
        );

        allPrograms.add(
                new AutoProgram(robot, "Goal Side: 2 Tip")
                        .setRunSide(AutoRunSide.GOAL)
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.WALL, LocalHiveLocation.LOWER))
                        .addCommand(new AutoCommandRepository.WallIntakeCommand())
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.WALL, LocalHiveLocation.UPPER))
                        .addCommand(new AutoCommandRepository.FlowerIntakeCommand(LocalFlowerLocation.UPPER))
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.WALL, LocalHiveLocation.UPPER))
                        .addCommand(new AutoCommandRepository.ParkCommand(AutoParkPosition.LOWER))
        );

        allPrograms.add(
                new AutoProgram(robot, "Goal Side: 3 Tip Partner")
                        .setRunSide(AutoRunSide.GOAL)
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.WALL, LocalHiveLocation.LOWER))
                        .addCommand(new AutoCommandRepository.WallIntakeCommand())
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.WALL, LocalHiveLocation.LOWER, 6000))
                        .addCommand(new AutoCommandRepository.FlowerIntakeCommand(LocalFlowerLocation.WALL))
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.WALL, LocalHiveLocation.LOWER))
                        .addCommand(new AutoCommandRepository.ParkCommand(AutoParkPosition.LOWER))
        );

        allPrograms.add(
                new AutoProgram(robot, "Goal Side: 3 Tip")
                        .setRunSide(AutoRunSide.GOAL)
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.WALL, LocalHiveLocation.LOWER))
                        .addCommand(new AutoCommandRepository.DeadPartnerIntake())
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.FLOWER, LocalHiveLocation.UPPER))
                        .addCommand(new AutoCommandRepository.FlowerIntakeCommand(LocalFlowerLocation.UPPER))
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.LEFT, LocalHiveLocation.UPPER))
                        .addCommand(new AutoCommandRepository.FlowerIntakeCommand(LocalFlowerLocation.WALL))
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.LEFT, LocalHiveLocation.LOWER))
                        .addCommand(new AutoCommandRepository.WallIntakeCommand())
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.LEFT, LocalHiveLocation.LOWER))
                        .addCommand(new AutoCommandRepository.ParkCommand(AutoParkPosition.LOWER))
        );

        allPrograms.add(
                new AutoProgram(robot, "Goal Side: 1 Tip Safe")
                        .setRunSide(AutoRunSide.GOAL)
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.WALL, LocalHiveLocation.LOWER))
                        .addCommand(new AutoCommandRepository.WallIntakeCommand())
                        .addCommand(new AutoCommandRepository.ScoreCommand(AutoScorePosition.WALL, LocalHiveLocation.LOWER))
                        .addCommand(new AutoCommandRepository.FlowerIntakeCommand(LocalFlowerLocation.WALL))
                        .addCommand(new AutoCommandRepository.ParkCommand(AutoParkPosition.LOWER))
        );
    }
}
