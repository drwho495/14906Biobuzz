package org.firstinspires.ftc.teamcode.Base;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import org.firstinspires.ftc.teamcode.Base.Utilities.MathUtils;

@Config
public class Parameters {
    public static double ACCEPTABLE_HEADING_ERROR = Math.toRadians(5);
    public static double SCORE_TRANSFER_VELOCITY = 2800;
    public static double MOTOR_VOLTAGE_TARGET = 12.0;
    public static double STATIC_SHOOTER_VELOCITY = 1400;
    public static double SHOOTER_READY_TOLERANCE = 100.0;
    public static double GATE_OPEN_POSITION = 15.0;
    public static double GATE_CLOSED_POSITION = 120.0;
    public static long SHOOTER_TRANSFER_TIME = 1000;
    public static long TRANSFER_START_DELAY_TIME = 250;
    public static double TRANSFER_OVERCURRENT_THRESHOLD = 4.5;
    public static double FLOWER_MECHANISM_SERVO_OFFSET = 18;
    public static double FLOWER_MECHANISM_SERVO_DOWN = 0;
    public static double FLOWER_MECHANISM_SERVO_UP = 80;

    public static double FLOWER_INTAKE_DISTANCE = 17;
    public static double FLOWER_BACK_AWAY_DISTANCE = 10;

    public static double LEFT_BRAKE_SERVO_OFFSET = 195;
    public static double RIGHT_BRAKE_SERVO_OFFSET = 125;
    public static double BRAKE_DOWN_POSITION = 110.0;
    public static double BRAKE_UP_POSITION = 0;

    public static Vector2D FIELD_CENTER = Vector2D.cartesian(70.75, 70.75);
    public static Pose ORIGIN_RED = new Pose(7.875, 8, Math.PI/2);
    public static Pose ORIGIN_BLUE = MathUtils.rotateAboutFieldCenter(ORIGIN_RED, Math.PI);
    public static Pose GOAL_RED_AUTO_START = new Pose(54.65, 7.401, Math.toRadians(270));
    public static Pose GOAL_BLUE_AUTO_START = MathUtils.rotateAboutFieldCenter(GOAL_RED_AUTO_START, Math.PI);
    public static Pose FLOWER_RED_AUTO_START = new Pose(36, 133, Math.toRadians(90));
    public static Pose FLOWER_BLUE_AUTO_START = MathUtils.rotateAboutFieldCenter(FLOWER_RED_AUTO_START, Math.PI);

    public static double DRIVETRAIN_IS_MOVING_ANGULAR_SPEED = .3;
    public static double DRIVETRAIN_IS_MOVING_LINEAR_SPEED = .75;

    public static double ODOMETRY_X_OFFSET = 75.0;
    public static double ODOMETRY_Y_OFFSET = -50.0;
    public static double ODOMETRY_HEADING_SCALE = 0.9952574994604425;

    public static double HIVE_FAR_DISTANCE = 45.0;
    public static double HIVE_FAR_AIM_OFFSET = 10.0;
    public static double HIVE_SCORE_CIRCLE_RADIUS = 48.0;
}
