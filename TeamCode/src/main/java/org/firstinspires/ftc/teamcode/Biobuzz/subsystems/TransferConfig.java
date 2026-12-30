package org.firstinspires.ftc.teamcode.Biobuzz.subsystems;

import com.acmerobotics.dashboard.config.Config;

/**
 * Configuration class for the TransferSubsystem.
 * Exposes hardware names and tuning constants to FTC Dashboard (@Config).
 */
@Config
public class TransferConfig {

    // Hardware Map Device Names
    public static String SERVO_NAME = "transferServo";
    public static String FRONT_GATE_SERVO = "frontGateServo";
    public static String BACK_GATE_SERVO = "backGateServo";
    public static String ENCODER_NAME = "leftFront_leftOdometry";
    public static String COLOR_SENSOR_TOP_NAME = "transferColorTop";
    public static String COLOR_SENSOR_LEFT_NAME = "transferColorLeft";
    public static String COLOR_SENSOR_RIGHT_NAME = "transferColorRight";
    public static String COLOR_SENSOR_BOTTOM_FRONT_NAME = "transferColorBottomFront";
    public static String COLOR_SENSOR_RAMP_BACK_NAME = "intakeColorRampBack";
    public static String COLOR_SENSOR_RAMP_FRONT_NAME = "intakeColorRampFront";

    public static String MAGNET_SENSOR_NAME = "magnetSensor";

    // Servo Power Constants
    public static double FORWARD_POWER = 0.5;
    public static double REVERSE_POWER = -0.09;
    public static double STOP_POWER = 0.0;

    // Front Gate Servo Position Constants
    public static double FRONT_GATE_OPEN_POS = 0.0;
    public static double FRONT_GATE_CLOSED_POS = 0.65;
    public static double BACK_GATE_OPEN_POS = 0.0;
    public static double BACK_GATE_CLOSE_POS = 0.65;

    // REV Through Bore Encoder Constants (8192 ticks per revolution in Quadrature mode)
    public static double TICKS_PER_REV = 8192.0;
    public static double TICKS_PER_SLOT = TICKS_PER_REV / 4.0; // 2048 ticks per 90-degree quadrant
    public static boolean ENCODER_REVERSED = false;

    // Velocity PIDF Gains (Shooting Mode)
    public static double VELOCITY_P = 0.0;
    public static double VELOCITY_I = 0.0;
    public static double VELOCITY_D = 0.0;
    public static double VELOCITY_F = 0.0; // 1.0 / Max_Velocity_Ticks_Per_Sec

    // Position PIDF & Predictive Deceleration Gains (Intake Mode)
    public static double POSITION_P = 0.000250;
    public static double POSITION_I = 0.0;
    public static double POSITION_D = 0.00001;
    public static double POSITION_F = 0.0003;               // Static friction feedforward offset for CR Servo
    public static double MAX_DECEL_TICKS_PER_SEC2 = 6000.0; // Ticks/sec^2 deceleration limit

    // Operating Target Velocities
    public static double SHOOT_VELOCITY_TICKS_PER_SEC = 2800.0;  // Fast forward velocity for shooting
    public static double INTAKE_VELOCITY_TICKS_PER_SEC = -1800.0; // Fast reverse velocity for intaking
    public static double CREEP_VELOCITY_TICKS_PER_SEC = -300.0;   // Slow reverse velocity for final alignment

    // Color Sensor Detection Thresholds (Combined Transfer & Intake Ramp)
    public static double DISTANCE_THRESHOLD_MM_TRANSFER = 40.0;
    public static double DISTANCE_THRESHOLD_MM_BACK_RAMP = 40.0; // Distance in mm to consider a ball present
    public static double DISTANCE_THRESHOLD_MM_FRONT_RAMP = 50.0;

    public static float RED_MIN_RATIO = 0.35f;          // Min red/total ratio for Red ball
    public static float BLUE_MIN_RATIO = 0.38f;         // Min blue/total ratio for Blue ball
    public static float YELLOW_BLUE_MAX = 0.31f;
    public static float YELLOW_RED_MIN_RATIO = 0.19f;   // Min red ratio for Yellow ball
    public static float YELLOW_GREEN_MIN_RATIO = 0.25f; // Min green ratio for Yellow ball (raised from 0.30f to differentiate from Red)

    /*
    Nectar and Pollen RBG Values

    🐝 Red nectar: R: 0.47 B: 0.21 G: 0.32
    🐝 Blue nectar: R: 0.10 B: 0.67 G: 0.23
    🐝 Pollen: R: 0.29 B: 0.19 G: 0.52
     */

    public static boolean AUTO_TRANSFER = true;

    public static boolean AUTO_SQUISH = true;

    // Private constructor prevents instantiation
    private TransferConfig() {}
}
