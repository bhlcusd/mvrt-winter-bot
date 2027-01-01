package frc.robot.subsystems.intake;

import com.ctre.phoenix6.signals.MotorAlignmentValue;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.devices.motor.MotorConfig.GravityType;
import frc.robot.devices.motor.MotorConfig.MeasurementUnit;

public final class IntakeConstants {

    private IntakeConstants() {}

    // Controls
    public static final double INTAKE_MANUAL_VOLTS = 8;
    public static final double ROLL_MANUAL_VOLTS = 8;

    public static final double SCORE_LOW_ROLL_DEG = 20;
    public static final double SCORE_MED_ROLL_DEG = 30;
    public static final double SCORE_HIGH_ROLL_DEG = 40;

    public static final double STOW_ANGLE_DEG = 0.0;
    public static final double MIN_ROLL_ANGLE_DEG = 0.0;
    public static final double MAX_ROLL_ANGLE_DEG = 90.0;
    public static final double ANGLE_TOLERANCE_DEG = 1.5;
    public static final double ANGLE_VELOCITY_TOLERANCE_DEGPS = 10.0;

    public static final double INTAKE_VELOCITY_DEGPS = 6000.0;
    public static final double EXPEL_VELOCITY_DEGPS = -6000.0;

    public static final double SCORE_SETTLE_TIME_S = 0.2;
    public static final double SCORE_STAGE_TIMEOUT_S = 4.0;

    // Intake
    public static final int INTAKE_MOTOR_ID = 4;
    public static final String INTAKE_MOTOR_CANBUS = "rio";
    public static final boolean INTAKE_MOTOR_INVERTED = false;
    public static final boolean INTAKE_MOTOR_BRAKE = true;
    public static final int INTAKE_MOTOR_FOLLOWER_ID = 5;
    public static final MotorAlignmentValue INTAKE_MOTOR_FOLLOWER_ALIGNMENT = MotorAlignmentValue.Opposed;
    
    public static final boolean INTAKE_MOTOR_FOC = true;
    public static final double INTAKE_MOTOR_SENSOR_TO_MECH_RATIO = 4;

    public static final double INTAKE_MOTOR_KS = 0.5;
    public static final double INTAKE_MOTOR_KV = 0.49;
    public static final double INTAKE_MOTOR_KA = 0.003;
    public static final double INTAKE_MOTOR_KG = 0.0;
    public static final double INTAKE_MOTOR_KP = 0.08;
    public static final double INTAKE_MOTOR_KI = 0.0;
    public static final double INTAKE_MOTOR_KD = 0.0;
    public static final GravityType INTAKE_MOTOR_GRAVITY_TYPE = GravityType.NONE;

    public static final double INTAKE_MOTOR_MM_CRUISE_VELOCITY_DEGPS = 6000.0;
    public static final double INTAKE_MOTOR_MM_ACCELERATION_DEGPS2 = 15000.0;
    public static final double INTAKE_MOTOR_MM_JERK_DEGPS3 = 75000.0;

    public static final MeasurementUnit INTAKE_MOTOR_MEASUREMENT_UNIT = MeasurementUnit.DEGREES;
    public static final DCMotor INTAKE_MOTOR_SIM_MOTOR = DCMotor.getKrakenX60Foc(2);
    public static final double INTAKE_MOTOR_SIM_GEARING = 4.0;
    public static final double INTAKE_MOTOR_SIM_MOI_KGM2 = 0.002;

    // Roll motor
    public static final int ROLL_MOTOR_ID = 6;
    public static final String ROLL_MOTOR_CANBUS = "rio";
    public static final boolean ROLL_MOTOR_INVERTED = false;
    public static final boolean ROLL_MOTOR_BRAKE = true;

    public static final boolean ROLL_MOTOR_FOC = true;
    public static final double ROLL_MOTOR_SENSOR_TO_MECH_RATIO = 70;

    public static final double ROLL_MOTOR_KS = 0.5;
    public static final double ROLL_MOTOR_KV = 8.5;
    public static final double ROLL_MOTOR_KA = 0.03;
    public static final double ROLL_MOTOR_KG = 0.2;
    public static final double ROLL_MOTOR_KP = 12.0;
    public static final double ROLL_MOTOR_KI = 0.0;
    public static final double ROLL_MOTOR_KD = 3.0;
    public static final GravityType ROLL_MOTOR_GRAVITY_TYPE = GravityType.ARM;

    public static final double ROLL_MOTOR_MM_CRUISE_VELOCITY_DEGPS = 140.0;
    public static final double ROLL_MOTOR_MM_ACCELERATION_DEGPS2 = 450.0;
    public static final double ROLL_MOTOR_MM_JERK_DEGPS3 = 2700.0;

    public static final MeasurementUnit ROLL_MOTOR_MEASUREMENT_UNIT = MeasurementUnit.DEGREES;
    public static final DCMotor ROLL_MOTOR_SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
    public static final double ROLL_MOTOR_SIM_GEARING = 70.0;
    public static final double ROLL_MOTOR_SIM_MOI_KGM2 = 0.15;

    // Intake2d
    public static final int VISUALIZER_WIDTH = 10;
    public static final int VISUALIZER_HEIGHT = 10;
    public static final double LINE_WIDTH = 2;
    public static final double INTAKE_LENGTH = 6;
    public static final double INTAKE_ANGLE = 90;
    public static final double ROLL_LENGTH = 3;
    public static final double ROLL_ANGLE = 0;

}
