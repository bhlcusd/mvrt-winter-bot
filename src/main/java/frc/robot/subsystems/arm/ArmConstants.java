package frc.robot.subsystems.arm;

import com.ctre.phoenix6.signals.MotorAlignmentValue;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.devices.motor.MotorConfig.GravityType;
import frc.robot.devices.motor.MotorConfig.MeasurementUnit;

public final class ArmConstants {

    private ArmConstants() {}

    // Controls
    public static final double STOW_ANGLE_DEG = 0.0;
    public static final double MIN_ANGLE_DEG = 0.0;
    public static final double MAX_ANGLE_DEG = 90.0;
    public static final double ANGLE_TOLERANCE_DEG = 1.5;
    public static final double ANGLE_VELOCITY_TOLERANCE_DEGPS = 5.0;

    public static final double STOW_LENGTH_M = 0.65;
    public static final double MIN_LENGTH_M = 0.65;
    public static final double MAX_LENGTH_M = 2.0;
    public static final double LENGTH_TOLERANCE_M = 0.02;
    public static final double LENGTH_VELOCITY_TOLERANCE_MPS = 0.05;

    public static final double SCORE_SETTLE_TIME_S = 0.2;
    public static final double SCORE_STAGE_TIMEOUT_S = 4.0;

    // NOTE: These values are just guesstimates, they have no real bearing (they can be changed at any time)
    public static final double EXTEND_SCORE_LOW_M = 0.75;
    public static final double EXTEND_SCORE_MED_M = 1;
    public static final double EXTEND_SCORE_HIGH_M = 1.25;

    public static final double ROTATE_SCORE_LOW_DEG = 30;
    public static final double ROTATE_SCORE_MED_DEG = 45;
    public static final double ROTATE_SCORE_HIGH_DEG = 60;

    public static final double MANUAL_VOLTAGE_V = 2.5;

    // Rotate
    public static final MeasurementUnit ROTATE_MOTOR_MEASUREMENT_UNIT = MeasurementUnit.DEGREES;
    public static final GravityType ROTATE_MOTOR_GRAVITY_TYPE = GravityType.ARM;

    public static final boolean ROTATE_MOTOR_FOC = true;
    public static final double ROTATE_MOTOR_SENSOR_TO_MECH_RATIO = 70;

    public static final double ROTATE_MOTOR_KS = 0.8;
    public static final double ROTATE_MOTOR_KV = 8.5;
    public static final double ROTATE_MOTOR_KA = 0.54;
    public static final double ROTATE_MOTOR_KG = 1.05;
    public static final double ROTATE_MOTOR_KP = 13.5;
    public static final double ROTATE_MOTOR_KI = 0.0;
    public static final double ROTATE_MOTOR_KD = 5.4;

    public static final int ROTATE_MOTOR_ID = 2;
    public static final int ROTATE_MOTOR_FOLLOWER_ID = 3;
    public static final boolean ROTATE_MOTOR_INVERTED = false;
    public static final boolean ROTATE_MOTOR_BRAKE = true;
    public static final String ROTATE_MOTOR_CANBUS = "rio";
    public static final MotorAlignmentValue ROTATE_MOTOR_FOLLOWER_ALIGNMENT = MotorAlignmentValue.Opposed;

    public static final double ROTATE_MOTOR_MM_CRUISE_VELOCITY_DEGPS = 150.0;
    public static final double ROTATE_MOTOR_MM_ACCELERATION_DEGPS2 = 600.0;
    public static final double ROTATE_MOTOR_MM_JERK_DEGPS3 = 4000.0;
    public static final DCMotor ROTATE_MOTOR_SIM_MOTOR = DCMotor.getKrakenX60Foc(2);
    public static final double ROTATE_MOTOR_SIM_GEARING = 70.0;
    public static final double ROTATE_MOTOR_SIM_MOI_KGM2 = 6.0;

    // Extend
    public static final MeasurementUnit EXTEND_MOTOR_MEASUREMENT_UNIT = MeasurementUnit.METERS;
    public static final GravityType EXTEND_MOTOR_GRAVITY_TYPE = GravityType.ELEVATOR;

    public static final boolean EXTEND_MOTOR_FOC = true;
    public static final double EXTEND_MOTOR_SENSOR_TO_MECH_RATIO = 23.14;

    public static final double EXTEND_MOTOR_KS = 0.25;
    public static final double EXTEND_MOTOR_KV = 2.8;
    public static final double EXTEND_MOTOR_KA = 0.07;
    public static final double EXTEND_MOTOR_KG = 0.8;
    public static final double EXTEND_MOTOR_KP = 7.0;
    public static final double EXTEND_MOTOR_KI = 0.0;
    public static final double EXTEND_MOTOR_KD = 1.4;

    public static final int EXTEND_MOTOR_ID = 0;
    public static final int EXTEND_MOTOR_FOLLOWER_ID = 1;
    public static final boolean EXTEND_MOTOR_INVERTED = false;
    public static final boolean EXTEND_MOTOR_BRAKE = true;
    public static final String EXTEND_MOTOR_CANBUS = "rio";
    public static final MotorAlignmentValue EXTEND_MOTOR_FOLLOWER_ALIGNMENT = MotorAlignmentValue.Opposed;

    public static final double EXTEND_MOTOR_MM_CRUISE_VELOCITY_MPS = 2.0;
    public static final double EXTEND_MOTOR_MM_ACCELERATION_MPS2 = 10.0;
    public static final double EXTEND_MOTOR_MM_JERK_MPS3 = 60.0;
    public static final DCMotor EXTEND_MOTOR_SIM_MOTOR = DCMotor.getKrakenX60Foc(2);
    public static final double EXTEND_MOTOR_SIM_GEARING = 23.14;
    public static final double EXTEND_MOTOR_SIM_MOI_KGM2 = 0.10;

    // Arm2d
    public static final double VISUALIZER_WIDTH = 10;
    public static final double VISUALIZER_HEIGHT = 10;
    public static final double LINE_WIDTH = 2;
    public static final double ARM_LENGTH = 5;
    public static final double ARM_ANGLE = 0;
}
