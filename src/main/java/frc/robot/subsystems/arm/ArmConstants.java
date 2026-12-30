package frc.robot.subsystems.arm;

import com.ctre.phoenix6.signals.MotorAlignmentValue;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.devices.motor.MotorConfig.GravityType;
import frc.robot.devices.motor.MotorConfig.MeasurementUnit;

public final class ArmConstants {

    private ArmConstants() {}

    // Controls
    public static final double STOW_ANGLE_DEG = 0.0;
    public static final double MOVING_VELOCITY_DEGPS = 10.0;
    public static final double IDLE_VOLTAGE_V = 0.0;
    public static final double TARGET_VOLTAGE_V = 10.0;
    public static final double ANGLE_TOLERANCE_DEG = 0.5;

    public static final double STOW_LENGTH_M = 1;
    public static final double TARGET_LENGTH_M = 12.0;
    public static final double LENGTH_TOLERANCE_M = 0.5;
    
    public static final double BUTTON_X_ANGLE_DEG = 80.0;
    public static final double TRIGGER_THRESHOLD = 0.8;
    public static final double TRIGGER_LENGTH_M = 15.0;
    public static final double DEFAULT_LENGTH_M = 0.0;

    // Rotate
    public static final MeasurementUnit ROTATE_MOTOR_MEASUREMENT_UNIT = MeasurementUnit.DEGREES;
    public static final GravityType ROTATE_MOTOR_GRAVITY_TYPE = GravityType.ARM;

    public static final double ROTATE_MOTOR_KS = 0.0;
    public static final double ROTATE_MOTOR_KV = 0.0;
    public static final double ROTATE_MOTOR_KA = 0.0;
    public static final double ROTATE_MOTOR_KG = 0.0;
    public static final double ROTATE_MOTOR_KP = 10.0;
    public static final double ROTATE_MOTOR_KI = 0.0;
    public static final double ROTATE_MOTOR_KD = 2.0;

    public static final int ROTATE_MOTOR_ID = 2;
    public static final int ROTATE_MOTOR_FOLLOWER_ID = 3;
    public static final boolean ROTATE_MOTOR_INVERTED = false;
    public static final boolean ROTATE_MOTOR_BRAKE = true;
    public static final String ROTATE_MOTOR_CANBUS = "rio";
    public static final MotorAlignmentValue ROTATE_MOTOR_FOLLOWER_ALIGNMENT = MotorAlignmentValue.Opposed;

    public static final double ROTATE_MOTOR_MM_CRUISE_VELOCITY_DEGPS = 90.0;
    public static final double ROTATE_MOTOR_MM_ACCELERATION_DEGPS2 = 180.0;
    public static final double ROTATE_MOTOR_MM_JERK_DEGPS3 = 900.0;
    public static final DCMotor ROTATE_MOTOR_SIM_MOTOR = DCMotor.getKrakenX60Foc(2);
    public static final double ROTATE_MOTOR_SIM_GEARING = 70.0;
    public static final double ROTATE_MOTOR_SIM_MOI_KGM2 = 0.05;

    public static final double ROTATE_MOTOR_MANUAL_VOLTAGE_V = 10;

    // Extend
    public static final MeasurementUnit EXTEND_MOTOR_MEASUREMENT_UNIT = MeasurementUnit.METERS;
    public static final GravityType EXTEND_MOTOR_GRAVITY_TYPE = GravityType.ELEVATOR;

    public static final double EXTEND_MOTOR_KS = 0.0;
    public static final double EXTEND_MOTOR_KV = 0.0;
    public static final double EXTEND_MOTOR_KA = 0.0;
    public static final double EXTEND_MOTOR_KG = 0.0;
    public static final double EXTEND_MOTOR_KP = 10.0;
    public static final double EXTEND_MOTOR_KI = 0.0;
    public static final double EXTEND_MOTOR_KD = 2.0;

    public static final int EXTEND_MOTOR_ID = 0;
    public static final int EXTEND_MOTOR_FOLLOWER_ID = 1;
    public static final boolean EXTEND_MOTOR_INVERTED = false;
    public static final boolean EXTEND_MOTOR_BRAKE = true;
    public static final String EXTEND_MOTOR_CANBUS = "rio";
    public static final MotorAlignmentValue EXTEND_MOTOR_FOLLOWER_ALIGNMENT = MotorAlignmentValue.Opposed;

    public static final double EXTEND_MOTOR_MM_CRUISE_VELOCITY_MPS = 90.0;
    public static final double EXTEND_MOTOR_MM_ACCELERATION_MPS2 = 180.0;
    public static final double EXTEND_MOTOR_MM_JERK_MPS3 = 900.0;
    public static final DCMotor EXTEND_MOTOR_SIM_MOTOR = DCMotor.getKrakenX60Foc(2);
    public static final double EXTEND_MOTOR_SIM_GEARING = 70.0;
    public static final double EXTEND_MOTOR_SIM_MOI_KGM2 = 0.05;

    public static final double EXTEND_MOTOR_MANUAL_VOLTAGE_V = 10;

    // Arm2d
    public static final double VISUALIZER_WIDTH = 10;
    public static final double VISUALIZER_HEIGHT = 10;
    public static final double LINE_WIDTH = 2;
    public static final double ARM_LENGTH = 5;
    public static final double ARM_ANGLE = 0;
}
