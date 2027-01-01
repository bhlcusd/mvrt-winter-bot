package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.util.Color8Bit;

import static frc.robot.subsystems.arm.ArmConstants.*;

import frc.robot.application.superstructure.SS.ManualType;
import frc.robot.application.superstructure.SS.ScoreType;
import frc.robot.devices.motor.Motor;
import frc.robot.devices.motor.MotorConfig;
import frc.robot.subsystems.SubsystemBase; 

// TODO: find constant values for PID and MM | update Robot and SS
public class Arm extends SubsystemBase<Arm.Command> {

    public enum Command {
        DISABLED,
        IDLE,
        STOW,
        MANUAL,
        ROTATE,
        EXTEND,
        SCORE
    }

    public enum Travel {
        MOVING,
        HOLDING
    }

    public enum Manual {
        ROTATE,
        EXTEND
    }

    public enum Score {
        RETRACT,
        ROTATE,
        EXTEND,
        HOLDING
    }

    private static Arm instance;

    private final Motor rotateMotor;
    private final Motor extendMotor;

    private final Arm2d arm2d = new Arm2d("Arm2d", new Color8Bit(255, 0, 0));

    private double targetAngle_deg;
    private double targetLength_m;

    private Manual manual;
    private double manualVolts_v;

    public static Arm getInstance() {
        if (instance == null) {
            instance = new Arm();
        }

        return instance;
    }

    public Arm() {
        super("Arm");

        MotorConfig rotateMotorConfig = new MotorConfig(ROTATE_MOTOR_ID)
            .withFoc(ROTATE_MOTOR_FOC)
            .withCanbus(ROTATE_MOTOR_CANBUS)
            .withInverted(ROTATE_MOTOR_INVERTED)
            .withBrake(ROTATE_MOTOR_BRAKE)
            .withFollower(ROTATE_MOTOR_FOLLOWER_ID, ROTATE_MOTOR_FOLLOWER_ALIGNMENT)
            .withPIDGains(ROTATE_MOTOR_KP, ROTATE_MOTOR_KI, ROTATE_MOTOR_KD, ROTATE_MOTOR_GRAVITY_TYPE)
            .withFFGains(ROTATE_MOTOR_KS, ROTATE_MOTOR_KV, ROTATE_MOTOR_KA, ROTATE_MOTOR_KG)
            .withMotionMagic(ROTATE_MOTOR_MM_CRUISE_VELOCITY_DEGPS, ROTATE_MOTOR_MM_ACCELERATION_DEGPS2, ROTATE_MOTOR_MM_JERK_DEGPS3)
            .withSensorToMechanismRatio(ROTATE_MOTOR_SENSOR_TO_MECH_RATIO)
            .withSim(ROTATE_MOTOR_SIM_MOTOR, ROTATE_MOTOR_SIM_GEARING, ROTATE_MOTOR_SIM_MOI_KGM2)
            .withMeasurementUnit(ROTATE_MOTOR_MEASUREMENT_UNIT);
        
        MotorConfig extendMotorConfig = new MotorConfig(EXTEND_MOTOR_ID)
            .withFoc(EXTEND_MOTOR_FOC)
            .withCanbus(EXTEND_MOTOR_CANBUS)
            .withInverted(EXTEND_MOTOR_INVERTED)
            .withBrake(EXTEND_MOTOR_BRAKE)
            .withFollower(EXTEND_MOTOR_FOLLOWER_ID, EXTEND_MOTOR_FOLLOWER_ALIGNMENT)
            .withPIDGains(EXTEND_MOTOR_KP, EXTEND_MOTOR_KI, EXTEND_MOTOR_KD, EXTEND_MOTOR_GRAVITY_TYPE)
            .withFFGains(EXTEND_MOTOR_KS, EXTEND_MOTOR_KV, EXTEND_MOTOR_KA, EXTEND_MOTOR_KG)
            .withMotionMagic(EXTEND_MOTOR_MM_CRUISE_VELOCITY_MPS, EXTEND_MOTOR_MM_ACCELERATION_MPS2, EXTEND_MOTOR_MM_JERK_MPS3)
            .withSensorToMechanismRatio(EXTEND_MOTOR_SENSOR_TO_MECH_RATIO)
            .withSim(EXTEND_MOTOR_SIM_MOTOR, EXTEND_MOTOR_SIM_GEARING, EXTEND_MOTOR_SIM_MOI_KGM2)
            .withMeasurementUnit(EXTEND_MOTOR_MEASUREMENT_UNIT);
        
        this.rotateMotor = new Motor("RotateMotorPair", "arm", rotateMotorConfig);
        this.extendMotor = new Motor("ExtendMotorPair", "arm", extendMotorConfig);

        setCommand(Command.IDLE);
    }

    @Override
    public void inputPeriodic() {
        extendMotor.readInputs();
        rotateMotor.readInputs();
    }

    @Override
    public void outputPeriodic() {
        arm2d.setArmAngle(getCurrentAngle());
        arm2d.setArmLength(getCurrentLength());
        arm2d.periodic();

        Logger.recordOutput("Arm/Angle_deg", getCurrentAngle());
        Logger.recordOutput("Arm/AngleVelocity_degps", rotateMotor.getVelocity());
        Logger.recordOutput("Arm/Length_m", getCurrentLength());
        Logger.recordOutput("Arm/LengthVelocity_mps", extendMotor.getVelocity());
    }

    @Override
    public void handle() {
        switch(getCommand()) {
            case DISABLED:
                extendMotor.stop();
                rotateMotor.stop();
                break;
            case IDLE:
                rotateMotor.setMotionMagic(targetAngle_deg);
                extendMotor.setMotionMagic(targetLength_m);
                break;
            case STOW:
                rotateMotor.setMotionMagic(STOW_ANGLE_DEG);
                extendMotor.setMotionMagic(STOW_LENGTH_M);
                break;
            case MANUAL:
                if (firstLoop()) {
                    if (manual == null) {
                        manual = Manual.ROTATE;
                    }

                    setSubstate(manual);
                }

                switch ((Manual) getSubstate()) {
                    case ROTATE:
                        rotateMotor.setVoltage(manualVolts_v);
                        extendMotor.stop();
                        break;
                    case EXTEND:
                        rotateMotor.stop();
                        extendMotor.setVoltage(manualVolts_v);
                        break;
                }
                break;
            case ROTATE: // rotates the entire arm-elevator + intake
                if (firstLoop()) {
                    setSubstate(Travel.MOVING);
                }
            
                switch ((Travel) getSubstate()) {
                    case MOVING:
                        if (atTargetAngle()) {
                            setSubstate(Travel.HOLDING);
                        }

                        rotateMotor.setMotionMagic(targetAngle_deg);
                        break;
                    case HOLDING:
                        if (!atTargetAngle()) {
                            setSubstate(Travel.MOVING);
                        }

                        rotateMotor.setMotionMagic(targetAngle_deg);
                        break;
                }
                break;
            case EXTEND:
                if (firstLoop()) {
                    setSubstate(Travel.MOVING);
                }

                switch ((Travel) getSubstate()) {
                    case MOVING:
                        if (atTargetLength()) {
                            setSubstate(Travel.HOLDING);
                        }

                        extendMotor.setMotionMagic(targetLength_m);
                        break;
                    case HOLDING:
                        if (!atTargetLength()) {
                            setSubstate(Travel.MOVING);
                        }

                        extendMotor.setMotionMagic(targetLength_m);
                        break;
                }
                break;
            case SCORE:
                if (firstLoop()) {
                    setSubstate(Score.RETRACT);
                }

                switch ((Score) getSubstate()) {
                    case RETRACT:
                        rotateMotor.setMotionMagic(getCurrentAngle());
                        extendMotor.setMotionMagic(STOW_LENGTH_M);
                        
                        if (atLength(STOW_LENGTH_M)) {
                            setSubstate(Score.ROTATE);
                        }
                        break;
                    case ROTATE:
                        rotateMotor.setMotionMagic(targetAngle_deg);
                        extendMotor.setMotionMagic(STOW_LENGTH_M);

                        if (atTargetAngle()) {
                            setSubstate(Score.EXTEND);
                        }
                        break;
                    case EXTEND:
                        rotateMotor.setMotionMagic(targetAngle_deg);
                        extendMotor.setMotionMagic(targetLength_m);

                        if (atTargetLength()) {
                            setSubstate(Score.HOLDING);
                        }
                        break;
                    case HOLDING:
                        rotateMotor.setMotionMagic(targetAngle_deg);
                        extendMotor.setMotionMagic(targetLength_m);
                        break;
                }
                
                break;
            default:
                throw new IllegalArgumentException("invalid command: " + getCommand());
        }
    }

    public boolean atTargetAngle() {
        return Math.abs(getCurrentAngle() - targetAngle_deg) < ANGLE_TOLERANCE_DEG;
    }

    public boolean atAngle(double angle_deg) {
        return Math.abs(getCurrentAngle() - angle_deg) < ANGLE_TOLERANCE_DEG;
    }

    public boolean atTargetLength() {
        return Math.abs(getCurrentLength() - targetLength_m) < LENGTH_TOLERANCE_M;
    }

    public boolean atLength(double length_m) {
        return Math.abs(getCurrentLength() - length_m) < LENGTH_TOLERANCE_M;
    }

    public double getCurrentLength() {
        return extendMotor.getPosition();
    }
 
    public double getCurrentAngle() {
        return rotateMotor.getPosition(); 
    }

    public void setTargetAngle(double targetAngle) {
        this.targetAngle_deg = targetAngle;
    }

    public void setTargetLength(double targetLength) {
        this.targetLength_m = targetLength;
    }

    // Interface methods

    public void disable() {
        setCommand(Command.DISABLED);
    }

    public void idle() {
        setCommand(Command.IDLE);
    }

    public void stow() {
        setTargetAngle(STOW_ANGLE_DEG);
        setTargetLength(STOW_LENGTH_M);

        setCommand(Command.STOW);
    }

    public void rotateTo(double angle) {
        setTargetAngle(angle);
        setCommand(Command.ROTATE);
    }

    public void extendTo(double length) {
        setTargetLength(length);
        setCommand(Command.EXTEND);
    }
 
    public void manual(ManualType type, boolean extend) {
        // Retrieve manual values based on type
        switch (type) {
            case UP:
                manualVolts_v = MANUAL_VOLTAGE_V;
            case DOWN:
                manualVolts_v = -MANUAL_VOLTAGE_V;
                break;
            default:
                throw new IllegalArgumentException("invalid type" + type);
        }
        
        setCommand(Command.MANUAL);
        manual = extend ? Manual.EXTEND : Manual.ROTATE;
        setSubstate(manual);
    }

    public void score(ScoreType type) {
        // Handle scoring positions here by calling rotateTo/extendTo
        switch (type) {
            case HIGH:
                targetAngle_deg = ROTATE_SCORE_HIGH_DEG;
                targetLength_m = EXTEND_SCORE_HIGH_M;
                break;
            case MED:
                targetAngle_deg = ROTATE_SCORE_MED_DEG;
                targetLength_m = EXTEND_SCORE_MED_M;
                break;
            case LOW:
                targetAngle_deg = ROTATE_SCORE_LOW_DEG;
                targetLength_m = EXTEND_SCORE_LOW_M;
                break;
            default:
                throw new IllegalArgumentException("invalid type: " + type);
        }

        setCommand(Command.SCORE);
    }
}
