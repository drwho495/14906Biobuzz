package org.firstinspires.ftc.teamcode.Base.Auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Base.Field.Flower;
import org.firstinspires.ftc.teamcode.Base.Field.Hive;
import org.firstinspires.ftc.teamcode.Base.Field.LocalFlowerLocation;
import org.firstinspires.ftc.teamcode.Base.Field.LocalHiveLocation;
import org.firstinspires.ftc.teamcode.Base.Parameters;
import org.firstinspires.ftc.teamcode.Base.Policy.ShooterControlPolicy;
import org.firstinspires.ftc.teamcode.Base.RobotManager;
import org.firstinspires.ftc.teamcode.Base.Utilities.MathUtils;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class AutoCommandRepository {
    public static class ScoreCommand extends AutoCommand {
        private LocalHiveLocation localHive;
        private AutoScorePosition scorePosition;
        private long scoreDelay = 0;

        public ScoreCommand(AutoScorePosition scorePosition, LocalHiveLocation localHiveLocation, long scoreDelay) {
            this.scorePosition = scorePosition;
            this.localHive = localHiveLocation;
            this.scoreDelay = scoreDelay;
        }


        public ScoreCommand(AutoScorePosition scorePosition, LocalHiveLocation localHiveLocation) {
            this.scorePosition = scorePosition;
            this.localHive = localHiveLocation;
        }

        @Override
        public AutoCommandType getType() {
            return AutoCommandType.SCORE;
        }

        @Override
        public String getLabel() {
            return "Score Elements";
        }

        @Override
        public void execute(RobotManager robot, Pose startPose, AutoRunSide runSide, AutoCommand lastCommand, AutoCommand nextCommand) {
            Hive hive = robot.getHive(localHive);

            if (!robot.isShooterOn()) {
                robot.powerOnShooter();
            }

            robot.setIntakePower(0);

            Pose robotPose = robot.getPose();
            Pose scorePose;

            if (scorePosition == AutoScorePosition.LEFT) {
                if (localHive == LocalHiveLocation.UPPER) {
                    scorePose = robot.fixPose(32, 120);
                } else {
                    scorePose = robot.fixPose(32, 20);
                }
            } else if (scorePosition == AutoScorePosition.FLOWER && localHive == LocalHiveLocation.UPPER) {
                scorePose = robot.fixPose(47, 121);
            } else {
                scorePose = hive.getScorePoint();
            }

            double scoreHeading = hive.getScoreHeading(scorePose);

            if (robot.getShooterControlPolicy() == ShooterControlPolicy.MANUAL) {
                robot.setShooterVelocity(robot.getShooterVelocityFromRegression(scorePose, hive));
            }

            if (
                    localHive == LocalHiveLocation.UPPER
                            && scorePosition == AutoScorePosition.WALL
                            && robot.fixPose(robotPose).y() <= Parameters.FIELD_CENTER.y()
            ) {
                robot.runPathBlocking(
                        line(
                                robotPose,
                                robot.fixPose(33, 20)
                        )
                                .linear(robotPose.heading(), scoreHeading)
                                .with(Constants.foresightConfig.maxPathSpeed.at(.8))
                );

                robotPose = robot.getPose();
                robot.addPathTimeout(4000);
                robot.runPathBlocking(
                        curve(
                                robotPose,
                                robot.fixPose(35, 95),
                                robot.fixPose(35, 112),
                                scorePose.withY(scorePose.y() - robot.fixParameterDirection(20)).withX(scorePose.x() - robot.fixParameterDirection(3))
                        ).constant(scoreHeading)
                );

                robotPose = robot.getPose();

                robot.addPathTimeout(2000);
                robot.runPathBlocking(
                        line(
                                robotPose,
                                scorePose
                        )
                                .constant(scoreHeading)
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.6))
                );
            } else if (
                    localHive == LocalHiveLocation.UPPER
                            && lastCommand != null
                            && lastCommand.getType() == AutoCommandType.FLOWER_INTAKE
                            && scorePosition == AutoScorePosition.WALL
            ) {
                robot.runPathBlocking(
                        curve(
                                robotPose,
                                scorePose.withY(scorePose.y() - robot.fixParameterDirection(10)).withX(scorePose.x() + robot.fixParameterDirection(1)),
                                scorePose
                        ).linear(robotPose.heading(), scoreHeading)
                );

                robotPose = robot.getPose();

                robot.runPathBlocking(
                        line(
                                robotPose,
                                scorePose
                        )
                                .constant(scoreHeading)
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.6))
                );
            } else if (localHive == LocalHiveLocation.LOWER && lastCommand != null && lastCommand.getType() == AutoCommandType.WALL_INTAKE) {
                robot.runPathBlocking(
                        curve(
                                robotPose,
                                robot.fixPose(35, 15),
                                scorePose
                        )
                                .linear(robotPose.heading(), scoreHeading)
                );
            } else {
                robot.runPathBlocking(
                        line(
                                robotPose,
                                scorePose
                        )
                                .linear(robotPose.heading(), scoreHeading)
                );
            }

            robot.waitForPosition(2000, .5);
            robot.enableAimToHive(hive);
            robot.waitForStop(0, 450, 2, .5, 1000);

            if (scoreDelay != 0) {
                robot.sleep(scoreDelay);
            }

            robot.waitForShooter(2000);
            robot.startScoringCycle(false, true);

            robot.sleep(Parameters.SHOOTER_TRANSFER_TIME + 200);
            robot.stopScoringCycle();
        }
    }

    public static class WallIntakeCommand extends AutoCommand {
        @Override
        public AutoCommandType getType() {
            return AutoCommandType.WALL_INTAKE;
        }

        @Override
        public String getLabel() {
            return "Intake from Wall";
        }

        @Override
        public void execute(RobotManager robot, Pose startPose, AutoRunSide runSide, AutoCommand lastCommand, AutoCommand nextCommand) {
            double wallX = 9;
            double intakeHeading = robot.fixHeading(180);

            robot.setIntakePower(1);

            Pose robotPose = robot.getPose();
            robot.runPathBlocking(
                    curve(
                            robotPose,
                            robotPose.withX(robotPose.x() - robot.fixParameterDirection(15)).withY(robot.fixParameter(17)),
                            robot.fixPose(30, 10)
                    )
                            .linear(robotPose.heading(), intakeHeading)

            );

            robot.driveIntoWall(1, 500);

            robotPose = robot.getPose();
//            robot.addPathTimeout(1500);
            robot.runPathBlocking(
                    line(
                            robotPose,
                            robot.fixPose(wallX, robotPose.y() + .5)
                    )
                            .linear(robotPose.heading(), intakeHeading)
                            .with(Constants.foresightConfig.maxPathSpeed.at(.25))
            );

            robot.sleep(350);
        }
    }

    public static class DeadPartnerIntake extends AutoCommand {
        @Override
        public AutoCommandType getType() {
            return AutoCommandType.DEAD_PARTNER_INTAKE;
        }

        @Override
        public String getLabel() {
            return "Intake from Dead Partner";
        }

        @Override
        public void execute(RobotManager robot, Pose startPose, AutoRunSide runSide, AutoCommand lastCommand, AutoCommand nextCommand) {
            double intakeHeading = robot.fixHeading(90);

            Pose robotPose = robot.getPose();

            robot.addPathTimeout(3000);
            robot.runPathBlocking(
                    curve(
                            robotPose,
                            robot.fixPose(25, 70),
                            robot.fixPose(12, 90)
                    )
                            .linear(robotPose.heading(), intakeHeading, .3)
            );

            robot.setIntakePower(1);
            robot.driveIntoWall(1, 500);

            robotPose = robot.getPose();
            double wallX = robotPose.x() + .5;

            robot.addPathTimeout(3000);
            robot.runPathBlocking(
                    line(
                            robotPose,
                            robot.fixPose(wallX, 113)
                    )
                            .linear(robotPose.heading(), intakeHeading)
                            .with(Constants.foresightConfig.maxPathSpeed.at(.5))
            );

            robotPose = robot.getPose();
            double intakeY = robotPose.y();
            double retractY = intakeY - 3;

            for (int i = 0; i < 3; i++) {
                robot.addPathTimeout(500);
                robot.runPathBlocking(
                        line(
                                robotPose,
                                robot.fixPose(wallX, retractY)
                        )
                                .linear(robotPose.heading(), intakeHeading)
                );

                robotPose = robot.getPose();
                robot.addPathTimeout(1000);
                robot.runPathBlocking(
                        line(
                                robotPose,
                                robot.fixPose(wallX, intakeY)
                        )
                                .linear(robotPose.heading(), intakeHeading)
                                .with(Constants.foresightConfig.maxPathSpeed.at(.5))
                );

                robotPose = robot.getPose();
            }
        }
    }

    public static class FlowerIntakeCommand extends AutoCommand {
        private LocalFlowerLocation localFlower = null;

        public FlowerIntakeCommand(LocalFlowerLocation localFlower) {
            this.localFlower = localFlower;
        }

        @Override
        public AutoCommandType getType() {
            return AutoCommandType.FLOWER_INTAKE;
        }

        @Override
        public String getLabel() {
            return "Intake from Flower";
        }

        @Override
        public void execute(RobotManager robot, Pose startPose, AutoRunSide runSide, AutoCommand lastCommand, AutoCommand nextCommand) {
            Flower flower = robot.getFlower(localFlower);

            double headingOffset = Math.toRadians(-10);
            double headingPose = flower.getIntakeHeading() + headingOffset;

            Pose robotPose = robot.getPose();
            Pose intakePose = flower.getPoseFromCenter(Parameters.FLOWER_INTAKE_DISTANCE, headingOffset);
            Pose backAwayPose = MathUtils.distanceAlongDirection(intakePose, Parameters.FLOWER_BACK_AWAY_DISTANCE, flower.direction);

//            robot.runPathBlocking(
//                    curve(
//                            robotPose,
//                            robot.fixPose(backAwayPose.x() + 15, backAwayPose.y() - 30),
//                            backAwayPose
//                    ).linear(robotPose.heading(), headingPose)
//            );

            if (localFlower == LocalFlowerLocation.WALL && lastCommand.getType() == AutoCommandType.SCORE && ((ScoreCommand) lastCommand).localHive == LocalHiveLocation.UPPER) {
                robot.runPathBlocking(
                        curve(
                                robotPose,
                                new Pose(robotPose.x(), robotPose.y() - robot.fixParameterDirection(30)),
                                new Pose(robot.fixParameter(10), robotPose.y() - robot.fixParameterDirection(20)),
                                backAwayPose
                        ).linear(robotPose.heading(), headingPose)
                );
            } else {
                robot.runPathBlocking(
                        curve(
                                robotPose,
                                backAwayPose.withY(backAwayPose.y() - robot.fixParameterDirection(10)),
                                backAwayPose
                        ).linear(robotPose.heading(), headingPose)
                );
            }

            if (!robot.isFlowerMechanismDown()) {
//                robot.stopDriving();
                robot.lowerFlowerMechanism();
                robot.sleep(550);
            }

            robotPose = robot.getPose();
            robot.setIntakePower(1);
            robot.addPathTimeout(1000);
            robot.runPathBlocking(
                    line(
                            robotPose,
                            intakePose
                    )
                            .constant(headingPose)
                            .with(Constants.foresightConfig.maxPathSpeed.at(.55))
                    , false
            );

            robot.sleep(1000);

            robotPose = robot.getPose();
            robot.runPathBlocking(
                    line(
                            robotPose,
                            backAwayPose
                    )
                            .constant(headingPose)
            );
            robot.raiseFlowerMechanism();
            robot.sleep(350);

            robotPose = robot.getPose();
            robot.addPathTimeout(1000);
            robot.runPathBlocking(
                    line(
                            robotPose,
                            intakePose
                    )
                            .constant(headingPose)
                            .with(Constants.foresightConfig.maxPathSpeed.at(.5))
                    , false
            );
            robot.sleep(500);
            robot.setIntakePower(0);
        }
    }

    public static class ParkCommand extends AutoCommand {
        public AutoParkPosition parkPosition = AutoParkPosition.UPPER;

        public ParkCommand(AutoParkPosition position) {
            this.parkPosition = position;
        }

        public ParkCommand() {}

        public void setParkPosition(AutoParkPosition position) {
            parkPosition = position;
        }

        public AutoParkPosition getParkPosition() {
            return parkPosition;
        }

        @Override
        public AutoCommandType getType() {
            return AutoCommandType.PARK;
        }

        @Override
        public String getLabel() {
            return "Park";
        }

        @Override
        public void execute(RobotManager robot, Pose startPose, AutoRunSide runSide, AutoCommand lastCommand, AutoCommand nextCommand) {
            robot.powerOffShooter();

            Pose robotPose = robot.getPose();

            double parkX = 15;
            double decelerationScale = .0001;

            double parkHeading;

            if (robotPose.heading() > 0 && robotPose.heading() < Math.PI) {
                parkHeading = robot.fixHeading(90);
            } else {
                parkHeading = robot.fixHeading(270);
            }

            if (parkPosition == AutoParkPosition.LOWER) {
                if (robot.fixParameter(robotPose.y()) > Parameters.FIELD_CENTER.y()) {
                    robot.runPathBlocking(
                            curve(
                                    robotPose,
                                    robot.fixPose(40, 90),
                                    robot.fixPose(parkX, 93)
                            )
                                    .linear(robotPose.heading(), parkHeading)
                                    .with(Constants.foresightConfig.maxDecelerationScale.at(decelerationScale))
                    );
                } else {
                    robot.runPathBlocking(
                            curve(
                                    robotPose,
                                    new Pose(robotPose.x() - robot.fixParameterDirection(20), robot.fixParameter(30)),
                                    robot.fixPose(parkX, 96)
                            )
                                    .linear(robotPose.heading(), parkHeading)
                                    .with(Constants.foresightConfig.maxDecelerationScale.at(decelerationScale))
                    );
                }
            } else if (parkPosition == AutoParkPosition.UPPER) {
                robot.runPathBlocking(
                        curve(
                                robotPose,
                                new Pose(robotPose.x() - robot.fixParameterDirection(15), robot.fixParameter(110)),
                                robot.fixPose(parkX, 120)
                        )
                                .linear(robotPose.heading(), parkHeading)
                                .with(Constants.foresightConfig.maxDecelerationScale.at(decelerationScale))
                );
            }
        }
    }
}
