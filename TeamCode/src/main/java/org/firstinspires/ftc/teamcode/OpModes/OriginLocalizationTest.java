package org.firstinspires.ftc.teamcode.OpModes;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.OctoQuadLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import org.firstinspires.ftc.teamcode.Base.Parameters;
import org.firstinspires.ftc.teamcode.Base.RobotManager;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Utility(name = "Utility: Origin Localization Test", description = "Robot Localization Test, the robot should start on the bottom-left of the field (the origin).")
public class OriginLocalizationTest extends LinearOpMode {
    private RobotManager robot = new RobotManager();

    @Override
    public void runOpMode() throws InterruptedException {
        robot.initialize(this);
        robot.calibrateIMU();

        waitForStart();

        robot.setPose(Parameters.ORIGIN_RED);

        while (opModeIsActive()) {
            Pose robotPose = robot.getPose();

            if (gamepad1.bWasPressed()) {
                Constants.localizerConfig.xPodOffset.set(Parameters.ODOMETRY_X_OFFSET);
                Constants.localizerConfig.yPodOffset.set(Parameters.ODOMETRY_Y_OFFSET);
                Constants.localizerConfig.headingScalar.set(Parameters.ODOMETRY_HEADING_SCALE);

                robot.resetLocalizerConfig();
            }

            if (gamepad1.psWasPressed()) {
                robot.setPose(Parameters.ORIGIN_RED);
                robot.resetDriverAngle();
            }

            if (!Constants.IsLocalizationReady()) {
                telemetry.addLine("!!! LOCALIZATION NOT READY !!!");
                telemetry.addLine("!!! DO NOT DRIVE THE ROBOT !!!");
                telemetry.addLine();
            } else {
                robot.setDrivePowers(
                        -gamepad1.left_stick_x,
                        -gamepad1.left_stick_y,
                        -gamepad1.right_stick_x
                );
            }

            telemetry.addData("X: ", robotPose.x());
            telemetry.addData("Y: ", robotPose.y());
            telemetry.addData("Heading: ", Math.toDegrees(robotPose.heading()));
            telemetry.update();

            robot.update();
        }
    }
}
