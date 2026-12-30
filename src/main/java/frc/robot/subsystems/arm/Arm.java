package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.util.Color8Bit;

import static frc.robot.subsystems.arm.ArmConstants.*;
import frc.robot.devices.motor.Motor;
import frc.robot.devices.motor.MotorConfig;
import frc.robot.subsystems.SubsystemBase; 

// TODO: Add missing methods to interface between rotating or extending | find constant values | update Robot and SS
public class Arm extends SubsystemBase<Arm.Command> {

    public enum Command {
        DISABLED,
        IDLE,
        MANUAL,
        ROTATE,
        EXTEND
    }

    public enum TravelSubstate {
        MOVING,
        HOLDING
    }

    public enum Manual {
        ROTATE,
        EXTEND
    }

    private static Arm instance;

    private final Motor rotateMotor;
    private final Motor extendMotor;

    private final Arm2d arm2d = new Arm2d("Arm2d", new Color8Bit(255, 0, 0));

    private double targetAngle_deg;
    private double targetLength_m;

    public static Arm getInstance() {
        if(instance == null) {
            instance = new Arm();
            System.out.println("Arm initialized");
        }
        return instance;
    }

    public Arm() {
        super("Arm");

        MotorConfig rotateMotorConfig = new MotorConfig(ROTATE_MOTOR_ID)
                .withCanbus(ROTATE_MOTOR_CANBUS)
                .withInverted(ROTATE_MOTOR_INVERTED)
                .withBrake(ROTATE_MOTOR_BRAKE)
                .withFollower(ROTATE_MOTOR_FOLLOWER_ID, ROTATE_MOTOR_FOLLOWER_ALIGNMENT)
                .withPIDGains(ROTATE_MOTOR_KP, ROTATE_MOTOR_KI, ROTATE_MOTOR_KD, ROTATE_MOTOR_GRAVITY_TYPE)
                .withFFGains(ROTATE_MOTOR_KS, ROTATE_MOTOR_KV, ROTATE_MOTOR_KA, ROTATE_MOTOR_KG)
                .withMotionMagic(ROTATE_MOTOR_MM_CRUISE_VELOCITY_DEGPS, ROTATE_MOTOR_MM_ACCELERATION_DEGPS2, ROTATE_MOTOR_MM_JERK_DEGPS3)
                .withSim(ROTATE_MOTOR_SIM_MOTOR, ROTATE_MOTOR_SIM_GEARING, ROTATE_MOTOR_SIM_MOI_KGM2)
                .withMeasurementUnit(ROTATE_MOTOR_MEASUREMENT_UNIT);
        
        MotorConfig extendMotorConfig = new MotorConfig(EXTEND_MOTOR_ID)
                .withCanbus(EXTEND_MOTOR_CANBUS)
                .withInverted(EXTEND_MOTOR_INVERTED)
                .withBrake(EXTEND_MOTOR_BRAKE)
                .withFollower(EXTEND_MOTOR_FOLLOWER_ID, EXTEND_MOTOR_FOLLOWER_ALIGNMENT)
                .withPIDGains(EXTEND_MOTOR_KP, EXTEND_MOTOR_KI, EXTEND_MOTOR_KD, EXTEND_MOTOR_GRAVITY_TYPE)
                .withFFGains(EXTEND_MOTOR_KS, EXTEND_MOTOR_KV, EXTEND_MOTOR_KA, EXTEND_MOTOR_KG)
                .withMotionMagic(EXTEND_MOTOR_MM_CRUISE_VELOCITY_MPS, EXTEND_MOTOR_MM_ACCELERATION_MPS2, EXTEND_MOTOR_MM_JERK_MPS3)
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
            case MANUAL: 
                rotateMotor.setVoltage(ROTATE_MOTOR_MANUAL_VOLTAGE_V);
                extendMotor.setVoltage(EXTEND_MOTOR_MANUAL_VOLTAGE_V);
                break;
            case ROTATE: // only for the motor that goes up and down
                switch ((TravelSubstate) getSubstate()) {
                    case MOVING:
                        if (atTargetAngle()) {
                            setSubstate(TravelSubstate.HOLDING);
                        }
                        rotateMotor.setMotionMagic(targetAngle_deg);
                        break;
                    case HOLDING:
                        if (!atTargetAngle()) {
                            setSubstate(TravelSubstate.MOVING);
                        }
                        rotateMotor.setMotionMagic(targetAngle_deg);
                        break;
                }
                break;
            case EXTEND: // only for the motor that extends
                switch ((TravelSubstate) getSubstate()) {
                    case MOVING:
                        if (atTargetLength()) {
                            setSubstate(TravelSubstate.HOLDING);
                        }
                        extendMotor.setMotionMagic(targetLength_m);
                        break;
                    case HOLDING:
                        if (!atTargetLength()) {
                            setSubstate(TravelSubstate.HOLDING);
                        }
                        extendMotor.setMotionMagic(targetLength_m);
                        break;
                }
                break;
        }
    }

    public boolean atTargetAngle() {
        return Math.abs(getCurrentAngle() - targetAngle_deg) < ANGLE_TOLERANCE_DEG;
    }

    public boolean atTargetLength() {
        return Math.abs(getCurrentLength() - targetLength_m) < LENGTH_TOLERANCE_M;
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

    public void rotateTo(double angle) {
        setTargetAngle(angle);
        setCommand(Command.ROTATE);
    }

    public void extendTo(double length) {
        setTargetLength(length);
        setCommand(Command.EXTEND);
    }
 
    public void manualRotate() {
        setCommand(Command.MANUAL);
    }
}
