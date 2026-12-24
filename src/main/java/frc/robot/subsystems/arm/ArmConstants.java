package frc.robot.subsystems.arm;

import com.ctre.phoenix6.signals.MotorAlignmentValue;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.devices.motor.MotorConfig.GravityType;
import frc.robot.devices.motor.MotorConfig.MeasurementUnit;

public class ArmConstants {

    public ArmConstants() {}
    public static final MeasurementUnit MEASUREMENT_UNIT = MeasurementUnit.DEGREES;
    public static final MeasurementUnit MEASUREMENT_UNIT2 = MeasurementUnit.METERS;
    public static final GravityType GRAVITY_TYPE = GravityType.INTAKE;
    public static final double kS = 0.0;
    public static final double kV = 0.0;
    public static final double kA = 0.0;
    public static final double kG = 0.0;
    public static final double kP = 10.0;
    public static final double kI = 0.0;
    public static final double kD = 2.0;
    public static final int MOTOR_ID = 0;
    public static final int FOLLOWER_ID = 1;
    public static final boolean INVERTED = false;
    public static final boolean BRAKE = true;
    public static final String CANBUS = "rio";
    public static final MotorAlignmentValue FOLLOWER_ALIGNMENT = MotorAlignmentValue.Opposed;
    public static final double MM_CRUISE_VELOCITY_degps = 90.0;
    public static final double MM_ACCELERATION_degps2 = 180.0;
    public static final double MM_JERK_degps3 = 900.0;
    public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(2);
    public static final double SIM_GEARING = 70.0;
    public static final double SIM_MOI_kgm2 = 0.05;
    public static final double STOW_ANGLE = 0.0;
    public static final double MOVING_VELOCITY = 10.0;
    public static final double IDLE_VOLTS = 0.0;
    public static final double TARGET_VOLTS = 10.0;
    public static final double ANGLE_TOLERANCE_deg = 0.5;
    public static final double TARGET_LENGTH = 12.0;
    public static final double LENGTH_TOLERANCE_m = 0.5;
    public static final double BUTTON_X_ANGLE_deg = 80.0;
    public static final double TRIGGER_THRESHOLD = 0.8;
    public static final double TRIGGER_LENGTH = 15.0;
    public static final double DEFAULT_LENGTH = 0.0;

}