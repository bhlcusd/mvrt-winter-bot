package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.util.Color8Bit;

import static frc.robot.subsystems.arm.ArmConstants.*;

import frc.robot.application.superstructure.SS.ManualType;
import frc.robot.application.superstructure.SS.ScoreType;
import frc.robot.devices.motor.Motor;
import frc.robot.devices.motor.MotorConfig;
import frc.robot.subsystems.SubsystemBase; 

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

    private final Arm2d measured2d = new Arm2d(scope() + "/Measured2d", new Color8Bit(255, 0, 0));
    private final Arm2d setpoint2d = new Arm2d(scope() + "/Setpoint2d", new Color8Bit(100, 100, 100));

    private double targetAngle_deg = STOW_ANGLE_DEG;
    private double targetLength_m = STOW_LENGTH_M;

    private double holdAngle_deg = STOW_ANGLE_DEG;
    private double holdLength_m = STOW_LENGTH_M;
    private double heldAngle_deg = STOW_ANGLE_DEG;

    private ScoreType activeScoreType;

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
        
        this.rotateMotor = new Motor("RotateMotorPair", scope(), rotateMotorConfig);
        this.extendMotor = new Motor("ExtendMotorPair", scope(), extendMotorConfig);

        setCommand(Command.IDLE);
    }

    @Override
    public void inputPeriodic() {
        extendMotor.readInputs();
        rotateMotor.readInputs();
    }

    @Override
    public void outputPeriodic() {
        measured2d.setArmAngle(getCurrentAngle());
        measured2d.setArmLength(getCurrentLength());
        measured2d.periodic();

        setpoint2d.setArmAngle(targetAngle_deg);
        setpoint2d.setArmLength(targetLength_m);
        setpoint2d.periodic();

        Logger.recordOutput(scope() + "/Angle_deg", getCurrentAngle());
        Logger.recordOutput(scope() + "/TargetAngle_deg", targetAngle_deg);
        Logger.recordOutput(scope() + "/AngleVelocity_degps", rotateMotor.getVelocity());
        Logger.recordOutput(scope() + "/Length_m", getCurrentLength());
        Logger.recordOutput(scope() + "/TargetLength_m", targetLength_m);
        Logger.recordOutput(scope() + "/LengthVelocity_mps", extendMotor.getVelocity());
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
                    holdLength_m = getCurrentLength();
                    setSubstate(Travel.MOVING);
                }

                switch ((Travel) getSubstate()) {
                    case MOVING:
                        if (angleSettled()) {
                            setSubstate(Travel.HOLDING);
                        }

                        rotateMotor.setMotionMagic(targetAngle_deg);
                        extendMotor.setMotionMagic(holdLength_m);
                        break;
                    case HOLDING:
                        if (!atTargetAngle()) {
                            setSubstate(Travel.MOVING);
                        }

                        rotateMotor.setMotionMagic(targetAngle_deg);
                        extendMotor.setMotionMagic(holdLength_m);
                        break;
                }
                break;
            case EXTEND:
                if (firstLoop()) {
                    holdAngle_deg = getCurrentAngle();
                    setSubstate(Travel.MOVING);
                }

                switch ((Travel) getSubstate()) {
                    case MOVING:
                        if (lengthSettled()) {
                            setSubstate(Travel.HOLDING);
                        }

                        rotateMotor.setMotionMagic(holdAngle_deg);
                        extendMotor.setMotionMagic(targetLength_m);
                        break;
                    case HOLDING:
                        if (!atTargetLength()) {
                            setSubstate(Travel.MOVING);
                        }

                        rotateMotor.setMotionMagic(holdAngle_deg);
                        extendMotor.setMotionMagic(targetLength_m);
                        break;
                }
                break;
            case STOW:
                rotateMotor.setMotionMagic(targetAngle_deg);
                extendMotor.setMotionMagic(targetLength_m);
                break;
            case SCORE: 
                if (firstLoop()) {
                    setSubstate(Score.RETRACT);
                }

                switch ((Score) getSubstate()) {
                    case RETRACT:
                        if (substateInit()) {
                            heldAngle_deg = getCurrentAngle();
                        }

                        rotateMotor.setMotionMagic(heldAngle_deg);
                        extendMotor.setMotionMagic(STOW_LENGTH_M);

                        if ((lengthSettledAt(STOW_LENGTH_M) && substateElapsed(SCORE_SETTLE_TIME_S)) || substateElapsed(SCORE_STAGE_TIMEOUT_S)) {
                            setSubstate(Score.ROTATE);
                        }
                        break;
                    case ROTATE:
                        rotateMotor.setMotionMagic(targetAngle_deg);
                        extendMotor.setMotionMagic(STOW_LENGTH_M);

                        if ((angleSettled() && substateElapsed(SCORE_SETTLE_TIME_S)) || substateElapsed(SCORE_STAGE_TIMEOUT_S)) {
                            setSubstate(Score.EXTEND);
                        }
                        break;
                    case EXTEND:
                        rotateMotor.setMotionMagic(targetAngle_deg);
                        extendMotor.setMotionMagic(targetLength_m);

                        if ((lengthSettled() && substateElapsed(SCORE_SETTLE_TIME_S)) || substateElapsed(SCORE_STAGE_TIMEOUT_S)) {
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

    public boolean atTargetLength() {
        return Math.abs(getCurrentLength() - targetLength_m) < LENGTH_TOLERANCE_M;
    }

    public boolean atLength(double length_m) {
        return Math.abs(getCurrentLength() - length_m) < LENGTH_TOLERANCE_M;
    }

    private boolean angleSettled() {
        return atTargetAngle() && Math.abs(rotateMotor.getVelocity()) < ANGLE_VELOCITY_TOLERANCE_DEGPS;
    }

    private boolean lengthSettled() {
        return atTargetLength() && Math.abs(extendMotor.getVelocity()) < LENGTH_VELOCITY_TOLERANCE_MPS;
    }

    private boolean lengthSettledAt(double length_m) {
        return atLength(length_m) && Math.abs(extendMotor.getVelocity()) < LENGTH_VELOCITY_TOLERANCE_MPS;
    }

    public double getCurrentLength() {
        return extendMotor.getPosition();
    }
 
    public double getCurrentAngle() {
        return rotateMotor.getPosition(); 
    }

    public void setTargetAngle(double targetAngle) {
        this.targetAngle_deg = MathUtil.clamp(targetAngle, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
    }

    public void setTargetLength(double targetLength) {
        this.targetLength_m = MathUtil.clamp(targetLength, MIN_LENGTH_M, MAX_LENGTH_M);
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
        switch (type) {
            case UP:
                manualVolts_v = MANUAL_VOLTAGE_V;
                break;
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
        boolean restart = type != activeScoreType && isCommand(Command.SCORE);
        activeScoreType = type;

        switch (type) {
            case HIGH:
                setTargetAngle(ROTATE_SCORE_HIGH_DEG);
                setTargetLength(EXTEND_SCORE_HIGH_M);
                break;
            case MED:
                setTargetAngle(ROTATE_SCORE_MED_DEG);
                setTargetLength(EXTEND_SCORE_MED_M);
                break;
            case LOW:
                setTargetAngle(ROTATE_SCORE_LOW_DEG);
                setTargetLength(EXTEND_SCORE_LOW_M);
                break;
            default:
                throw new IllegalArgumentException("invalid type: " + type);
        }

        setCommand(Command.SCORE);

        if (restart) {
            setSubstate(Score.RETRACT);
        }
    }
}
