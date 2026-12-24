package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.Logger;

import static frc.robot.subsystems.arm.ArmConstants.*;
import frc.robot.devices.motor.Motor;
import frc.robot.devices.motor.MotorConfig;
import frc.robot.subsystems.SubsystemBase; 

public class Arm extends SubsystemBase<Arm.Command> {

    public enum Command {
        DISABLED,
        IDLE,
        GO_TO_LENGTH,
        HOMING, 
        MANUAL,
        GO_TO_ANGLE // only for one of the motors
    }

    public enum TravelSubstate {
        MOVING,
        HOLDING,
        EXTEND,
        INPLACE
    }

    private static Arm instance;
    private final Motor armExtenderMotor; //Motor for when the arm extends
    private final Motor armAngleMotor;  //Motor for when the entire hand changes angles
    private final MotorConfig armExtenderMotor_config; 
    private final MotorConfig armAngleMotor_config;

    private double targetAngle = STOW_ANGLE;
    private double targetVolts = TARGET_VOLTS;
    private double idleVolts = IDLE_VOLTS;
    private double targetVelocity = MOVING_VELOCITY;
    private double targetLength = TARGET_LENGTH;

    public static Arm getInstance() {
        if(instance == null) {
            instance = new Arm();
            System.out.println("Arm initialized");
        }
        return instance;
    }

    public Arm() {
        super("Arm");
        this.armExtenderMotor_config = new MotorConfig(MOTOR_ID)
                .withCanbus(CANBUS)
                .withInverted(INVERTED)
                .withBrake(BRAKE)
                .withFollower(FOLLOWER_ID, FOLLOWER_ALIGNMENT)
                .withPIDGains(kP, kI, kD, GRAVITY_TYPE)
                .withFFGains(kS, kV, kA, kG)
                .withMotionMagic(MM_CRUISE_VELOCITY_degps, MM_ACCELERATION_degps2, MM_JERK_degps3)
                .withSim(SIM_MOTOR, SIM_GEARING, SIM_MOI_kgm2)
                .withMeasurementUnit(MEASUREMENT_UNIT2);
        
        this.armExtenderMotor = new Motor("ArmExtenderMotorPair", "arm", this.armExtenderMotor_config);
        setCommand(Command.IDLE);

        this.armAngleMotor_config = new MotorConfig(MOTOR_ID)
                .withCanbus(CANBUS)
                .withInverted(INVERTED)
                .withBrake(BRAKE)
                .withFollower(FOLLOWER_ID, FOLLOWER_ALIGNMENT)
                .withPIDGains(kP, kI, kD, GRAVITY_TYPE)
                .withFFGains(kS, kV, kA, kG)
                .withMotionMagic(MM_CRUISE_VELOCITY_degps, MM_ACCELERATION_degps2, MM_JERK_degps3)
                .withSim(SIM_MOTOR, SIM_GEARING, SIM_MOI_kgm2)
                .withMeasurementUnit(MEASUREMENT_UNIT);
        
        this.armAngleMotor = new Motor("ArmAngleMotorPair", "arm", this.armAngleMotor_config);
        setCommand(Command.IDLE);
    }

    public void inputPeriodic() {
        armExtenderMotor.readInputs();
        armAngleMotor.readInputs();
    }

    public void handle() {
        switch(getCommand()) {
            case DISABLED:
                armExtenderMotor.stop();
                armAngleMotor.stop();
                break;
            case IDLE:
                armAngleMotor.setVoltage(idleVolts);
                armExtenderMotor.setVoltage(idleVolts);
                break;
            case HOMING:
                break;
            case MANUAL: 
                armAngleMotor.setVoltage(targetVolts);
                armExtenderMotor.setVoltage(targetVolts);
                break;
            case GO_TO_ANGLE: //only for the motor that goes up and down
                switch((TravelSubstate)getSubstate()) {
                    case MOVING:
                        if(atTargetAngle(ANGLE_TOLERANCE_deg)) {
                            setSubstate(TravelSubstate.HOLDING);
                        }
                        armAngleMotor.setMotionMagic(targetAngle);
                        break;
                    case HOLDING:
                        if(!atTargetAngle(ANGLE_TOLERANCE_deg)) {
                            setSubstate(TravelSubstate.MOVING);
                        }
                        armAngleMotor.setMotionMagic(targetAngle);
                        break;
                }
                break;
            case GO_TO_LENGTH: //only for the motor that extends
                switch((TravelSubstate)getSubstate()) {
                    case EXTEND:
                        if(atTargetLength(LENGTH_TOLERANCE_m)) {
                            setSubstate(TravelSubstate.INPLACE);
                        }
                        armExtenderMotor.setMotionMagic(targetLength);
                        break;
                    case INPLACE:
                        if(!atTargetLength(LENGTH_TOLERANCE_m)) {
                            setSubstate(TravelSubstate.INPLACE);
                        }
                        armExtenderMotor.setMotionMagic(targetLength);
                        break;
                }
                break;
        }
    }

    public boolean atTargetAngle(double angle) {
        return Math.abs(getCurrentAngle() - targetAngle) < angle;
    }

    public boolean atTargetLength(double length) {
        return Math.abs(getCurrentLength() - targetLength) < length;
    }

    public double getCurrentLength() {
        return armExtenderMotor.getPosition();
    }
 
    public double getCurrentAngle() {
        return armAngleMotor.getPosition(); 
    }

    public void setTargetAngle(double angle) {
        this.targetAngle = angle;
    }

    public void setTargetLength(double length) {
        this.targetLength = length;
    }

    public void goToAngle(double angle) {
        setTargetAngle(angle);
        setCommand(Command.GO_TO_ANGLE);
    }

    public void goToLength(double length) {
        setTargetLength(length);
        setCommand(Command.GO_TO_LENGTH);
    }
 
    public void goToVoltsManual(double valueVolts) {
        setTargetVolts(valueVolts);
        setCommand(Command.MANUAL);
    }

    public void setTargetVolts(double valueVolts) {
        this.targetVolts = valueVolts;
    }

    public void outputPeriodic() {
        Logger.recordOutput("Extender/Angle_deg", getCurrentAngle());
        Logger.recordOutput("Extender/TargetVelocity", targetVelocity);
        Logger.recordOutput("AngleArm/Angle_deg", getCurrentLength());
        Logger.recordOutput("AngleArm/TargetVelocity", targetVelocity);
    }
}
