package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.Logger;

import static frc.robot.subsystems.intake.IntakeConstants.*;
import frc.robot.devices.motor.Motor;
import frc.robot.devices.motor.MotorConfig;
import frc.robot.subsystems.SubsystemBase;

public class Intake extends SubsystemBase<Intake.Command> {

    public enum Command {
        DISABLED,
        IDLE,
        HOMING,
        GO_TO_ANGLE,
        MANUAL,
    }

    public enum TravelSubstate {
        MOVING,
        HOLDING
    }

    private static Intake instance;
    private final Motor intakeDrivingMotor;
    private final MotorConfig intakeDrivingMotor_config;

    private double targetAngle = STOW_ANGLE;
    private double targetVolts = IDLE_VOLTS;
    private double targetVelocity = MOVING_VELOCITY;

    public static Intake getInstance() {
        if (instance == null) {
            instance = new Intake();
            System.out.println("Intake initialized.");
        }
        return instance;
    }

    public Intake() {
        super("Intake");
        this.intakeDrivingMotor_config = new MotorConfig(MOTOR_ID)
                .withCanbus(CANBUS)
                .withInverted(INVERTED)
                .withFollower(FOLLOWER_ID, FOLLOWER_ALIGNMENT)
                .withBrake(BRAKE)
                .withPIDGains(kP, kI, kD, GRAVITY_TYPE)
                .withFFGains(kS, kV, kA, kG)
                .withMotionMagic(MM_CRUISE_VELOCITY_degps, MM_ACCELERATION_degps2, MM_JERK_degps3)
                .withSim(SIM_MOTOR, SIM_GEARING, SIM_MOI_kgm2)
                .withMeasurementUnit(MEASUREMENT_UNIT);

        this.intakeDrivingMotor = new Motor("IntakeMotorPair", "intake", this.intakeDrivingMotor_config);
        setCommand(Command.IDLE);
    }

    public void inputPeriodic() {
        intakeDrivingMotor.readInputs();
    }

    public void handle() {
        switch(getCommand()) {
            case DISABLED:
                intakeDrivingMotor.stop();
                break;
            
            case IDLE:
                intakeDrivingMotor.setVoltage(IDLE_VOLTS);
                break;
                
            case HOMING:
                break;
            
            case MANUAL:
                intakeDrivingMotor.setVoltage(TARGET_VOLTS);
                break;

            case GO_TO_ANGLE:
                switch((TravelSubstate)getSubstate()) {
                    case MOVING:
                        if(atTargetAngle(ANGLE_TOLERANCE_deg)) {
                            setSubstate(TravelSubstate.HOLDING);
                        }
                        intakeDrivingMotor.setMotionMagic(targetAngle);
                        break;
                    case HOLDING:
                        if(!atTargetAngle(ANGLE_TOLERANCE_deg)) {
                            setSubstate(TravelSubstate.MOVING);
                        }
                        intakeDrivingMotor.setMotionMagic(targetAngle);
                        break;
                }
                break;
        }
    }

    public boolean atTargetAngle(double angle){
        return Math.abs(getCurrentAngle() - targetAngle) < angle;
    }

    public double getCurrentAngle() {
        return intakeDrivingMotor.getPosition();
    }

    public void setTargetAngle(double angle) {
        this.targetAngle = angle;
    }

    public void goToVoltsManual(double inputVolts) {
        setTargetVolts(inputVolts);
        setCommand(Command.MANUAL);
    }

    public void goToAngle(double angle) {
        setTargetAngle(angle);
        setCommand(Command.GO_TO_ANGLE);
    }

    public void setTargetVolts(double inputtedVolts) {
        this.targetVolts = inputtedVolts;
    }

    public void outputPeriodic() {
        Logger.recordOutput("Intake/Angle_deg", getCurrentAngle());
        Logger.recordOutput("Intake/TargetVelocity", targetVelocity);
    }
}
