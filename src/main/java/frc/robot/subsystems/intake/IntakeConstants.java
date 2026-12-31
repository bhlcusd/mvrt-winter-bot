package frc.robot.subsystems.intake;

import com.ctre.phoenix6.signals.MotorAlignmentValue;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.devices.motor.MotorConfig.GravityType;
import frc.robot.devices.motor.MotorConfig.MeasurementUnit;

// TODO: Find constant values using CAD
public final class IntakeConstants {

    private IntakeConstants() {}

    // Controls
    public static final double MANUAL_LOW_VOLTS = 10;
    public static final double MANUAL_MED_VOLTS = 20;
    public static final double MANUAL_HIGH_VOLTS = 30;

    public static final double SCORE_LOW_ROLL_DEG = 20;
    public static final double SCORE_MED_ROLL_DEG = 20;
    public static final double SCORE_HIGH_ROLL_DEG = 20;

    // Intake
    public static final double STOW_ANGLE_DEG = 0.0;
    public static final double BUTTON_A_ANGLE_DEG = 80.0;
    public static final double ANGLE_TOLERANCE_DEG = 0.5;
    public static final double MOVING_VELOCITY_DEGPS = 10.0;

    public static final int INTAKE_MOTOR_ID = 0;
    public static final String INTAKE_MOTOR_CANBUS = "rio";
    public static final boolean INTAKE_MOTOR_INVERTED = false;
    public static final boolean INTAKE_MOTOR_BRAKE = true;
    public static final int INTAKE_MOTOR_FOLLOWER_ID = 1;
    public static final MotorAlignmentValue INTAKE_MOTOR_FOLLOWER_ALIGNMENT = MotorAlignmentValue.Opposed;

    public static final double INTAKE_MOTOR_KS = 0.0;
    public static final double INTAKE_MOTOR_KV = 0.0;
    public static final double INTAKE_MOTOR_KA = 0.0;
    public static final double INTAKE_MOTOR_KG = 0.0;
    public static final double INTAKE_MOTOR_KP = 10.0;
    public static final double INTAKE_MOTOR_KI = 0.0;
    public static final double INTAKE_MOTOR_KD = 2.0;
    public static final GravityType INTAKE_MOTOR_GRAVITY_TYPE = GravityType.NONE;

    public static final double INTAKE_MOTOR_MM_CRUISE_VELOCITY_DEGPS = 90.0;
    public static final double INTAKE_MOTOR_MM_ACCELERATION_DEGPS2 = 180.0;
    public static final double INTAKE_MOTOR_MM_JERK_DEGPS3 = 900.0;

    public static final MeasurementUnit INTAKE_MOTOR_MEASUREMENT_UNIT = MeasurementUnit.DEGREES;
    public static final DCMotor INTAKE_MOTOR_SIM_MOTOR = DCMotor.getKrakenX60Foc(2);
    public static final double INTAKE_MOTOR_SIM_GEARING = 70.0;
    public static final double INTAKE_MOTOR_SIM_MOI_KGM2 = 0.05;

    public static final double INTAKE_TOLERANCE_DEGPS = 1;

    // Roll motor
    public static final int ROLL_MOTOR_ID = 2;
    public static final String ROLL_MOTOR_CANBUS = "rio";
    public static final boolean ROLL_MOTOR_INVERTED = false;
    public static final boolean ROLL_MOTOR_BRAKE = true;

    public static final double ROLL_MOTOR_KS = 0.0;
    public static final double ROLL_MOTOR_KV = 0.0;
    public static final double ROLL_MOTOR_KA = 0.0;
    public static final double ROLL_MOTOR_KG = 0.0;
    public static final double ROLL_MOTOR_KP = 10.0;
    public static final double ROLL_MOTOR_KI = 0.0;
    public static final double ROLL_MOTOR_KD = 2.0;
    public static final GravityType ROLL_MOTOR_GRAVITY_TYPE = GravityType.NONE;

    public static final double ROLL_MOTOR_MM_CRUISE_VELOCITY_DEGPS = 90.0;
    public static final double ROLL_MOTOR_MM_ACCELERATION_DEGPS2 = 180.0;
    public static final double ROLL_MOTOR_MM_JERK_DEGPS3 = 900.0;

    public static final MeasurementUnit ROLL_MOTOR_MEASUREMENT_UNIT = MeasurementUnit.DEGREES;
    public static final DCMotor ROLL_MOTOR_SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
    public static final double ROLL_MOTOR_SIM_GEARING = 70.0;
    public static final double ROLL_MOTOR_SIM_MOI_KGM2 = 0.05;

    // Intake2d
    public static final int VISUALIZER_WIDTH = 10;
    public static final int VISUALIZER_HEIGHT = 10;
    public static final double LINE_WIDTH = 2;
    public static final double INTAKE_LENGTH = 6;
    public static final double INTAKE_ANGLE = 90;
    public static final double ROLL_LENGTH = 3;
    public static final double ROLL_ANGLE = 0;

}
