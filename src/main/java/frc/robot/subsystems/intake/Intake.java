package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.application.superstructure.SS.ManualType;
import frc.robot.application.superstructure.SS.ScoreType;
import frc.robot.devices.motor.Motor;
import frc.robot.devices.motor.MotorConfig;
import frc.robot.subsystems.SubsystemBase;

import static frc.robot.subsystems.intake.IntakeConstants.*;

public class Intake extends SubsystemBase<Intake.Command> {

    public enum Command {
        DISABLE,
        IDLE,
        STOW,
        ROLL,
        INTAKE,
        SCORE,
        MANUAL
    }

    public enum Travel {
        MOVING,
        HOLDING
    }

    public enum Score {
        ROLLING,
        INTAKING
    }

    private static Intake instance;

    private final Motor intakeMotor; // Controls the intake roller tubes
    private final Motor rollMotor; // Controls the roll of the carriage 

    private final Intake2d intake2d = new Intake2d("Intake2d", new Color8Bit(0, 255, 0));

    private double targetAngle_deg;

    public double manualVoltsIntake_v;
    public double manualVoltsRoll_v;

    public static Intake getInstance() {
        if (instance == null) {
            instance = new Intake();
        }
        
        return instance;
    }

    public Intake() {
        super("Intake");

        MotorConfig intakeMotorConfig = new MotorConfig(INTAKE_MOTOR_ID)
            .withFoc(INTAKE_MOTOR_FOC)
            .withCanbus(INTAKE_MOTOR_CANBUS)
            .withInverted(INTAKE_MOTOR_INVERTED)
            .withFollower(INTAKE_MOTOR_FOLLOWER_ID, INTAKE_MOTOR_FOLLOWER_ALIGNMENT)
            .withBrake(INTAKE_MOTOR_BRAKE)
            .withPIDGains(INTAKE_MOTOR_KP, INTAKE_MOTOR_KI, INTAKE_MOTOR_KD, INTAKE_MOTOR_GRAVITY_TYPE)
            .withFFGains(INTAKE_MOTOR_KS, INTAKE_MOTOR_KV, INTAKE_MOTOR_KA, INTAKE_MOTOR_KG)
            .withMotionMagic(INTAKE_MOTOR_MM_CRUISE_VELOCITY_DEGPS, INTAKE_MOTOR_MM_ACCELERATION_DEGPS2, INTAKE_MOTOR_MM_JERK_DEGPS3)
            .withSensorToMechanismRatio(INTAKE_MOTOR_SENSOR_TO_MECH_RATIO)
            .withSim(INTAKE_MOTOR_SIM_MOTOR, INTAKE_MOTOR_SIM_GEARING, INTAKE_MOTOR_SIM_MOI_KGM2)
            .withMeasurementUnit(INTAKE_MOTOR_MEASUREMENT_UNIT);

        MotorConfig rollMotorConfig = new MotorConfig(ROLL_MOTOR_ID)
            .withFoc(ROLL_MOTOR_FOC)
            .withCanbus(ROLL_MOTOR_CANBUS)
            .withInverted(ROLL_MOTOR_INVERTED)
            .withBrake(ROLL_MOTOR_BRAKE)
            .withPIDGains(ROLL_MOTOR_KP, ROLL_MOTOR_KI, ROLL_MOTOR_KD, ROLL_MOTOR_GRAVITY_TYPE)
            .withFFGains(ROLL_MOTOR_KS, ROLL_MOTOR_KV, ROLL_MOTOR_KA, ROLL_MOTOR_KG)
            .withMotionMagic(ROLL_MOTOR_MM_CRUISE_VELOCITY_DEGPS, ROLL_MOTOR_MM_ACCELERATION_DEGPS2, ROLL_MOTOR_MM_JERK_DEGPS3)
            .withSensorToMechanismRatio(ROLL_MOTOR_SENSOR_TO_MECH_RATIO)
            .withSim(ROLL_MOTOR_SIM_MOTOR, ROLL_MOTOR_SIM_GEARING, ROLL_MOTOR_SIM_MOI_KGM2)
            .withMeasurementUnit(ROLL_MOTOR_MEASUREMENT_UNIT);
        
        this.intakeMotor = new Motor("IntakeMotor", "intake", intakeMotorConfig);
        this.rollMotor = new Motor("RollMotor", "intake", rollMotorConfig);

        setCommand(Command.IDLE);
    }

    @Override
    public void inputPeriodic() {
        intakeMotor.readInputs();
        rollMotor.readInputs();
    }

    @Override
    public void outputPeriodic() {
        intake2d.setIntakeAngle(intakeMotor.getPosition());
        intake2d.setRollAngle(getRollAngle());
        intake2d.periodic();

        Logger.recordOutput("Intake/IntakeVelocity_degps", intakeMotor.getVelocity());
        Logger.recordOutput("Intake/RollAngle_deg", getRollAngle());
        Logger.recordOutput("Intake/TargetAngle_deg", targetAngle_deg);
        Logger.recordOutput("Intake/RollVelocity_degps", rollMotor.getVelocity());
    }

    @Override
    public void handle() {
        switch(getCommand()) {
            case DISABLE:
                intakeMotor.stop();
                rollMotor.stop();
                break;
            case IDLE:
                rollMotor.setMotionMagic(targetAngle_deg);
                intakeMotor.stop();
                break;
            case STOW:
                rollMotor.setMotionMagic(STOW_ANGLE_DEG);
                intakeMotor.stop();
                break;
            case MANUAL:
                rollMotor.setVoltage(manualVoltsRoll_v);
                intakeMotor.setVoltage(manualVoltsIntake_v);
                break;
            case ROLL:
                if (firstLoop()) {
                    setSubstate(Travel.MOVING);
                }

                switch ((Travel) getSubstate()) {
                    case MOVING:
                        if (atTargetAngle()) {
                            setSubstate(Travel.HOLDING);
                        }

                        rollMotor.setMotionMagic(targetAngle_deg);
                        break;
                    case HOLDING:
                        if (!atTargetAngle()) {
                            setSubstate(Travel.MOVING);
                        }

                        rollMotor.setMotionMagic(targetAngle_deg);
                        break;
                }

                break;
            case INTAKE:
                rollMotor.setMotionMagic(getRollAngle());
                intakeMotor.setMotionMagicVelocity(INTAKE_MOTOR_MM_CRUISE_VELOCITY_DEGPS);
                break;
            case SCORE:
                if (firstLoop()) {
                    setSubstate(Score.ROLLING);
                }

                switch ((Score) getSubstate()) {
                    case ROLLING:
                        rollMotor.setMotionMagic(targetAngle_deg);
                        intakeMotor.stop();

                        if (atTargetAngle()) {
                            setSubstate(Score.INTAKING);
                        }
                        break;
                    case INTAKING:
                        rollMotor.setMotionMagic(targetAngle_deg);
                        intakeMotor.setMotionMagicVelocity(INTAKE_MOTOR_MM_CRUISE_VELOCITY_DEGPS);
                        break;
                }

                break;
        }
    }

    public boolean atTargetAngle(){
        return Math.abs(getRollAngle() - targetAngle_deg) <= ANGLE_TOLERANCE_DEG;
    }

    public double getRollAngle() {
        return rollMotor.getPosition();
    }

    public void setTargetAngle(double angle) {
        this.targetAngle_deg = angle;
    }

    // Interface methods

    public void disable() {
        setCommand(Command.DISABLE);
    }

    public void idle() {
        setCommand(Command.IDLE);
    }

    public void stow() {
        setCommand(Command.STOW);
    }

    public void travelTo(double angle) {
        setTargetAngle(angle);
        setCommand(Command.ROLL);
    }

    public void intake() {
        setCommand(Command.INTAKE);
    }

    public void manual(ManualType type, boolean intake) {
        switch (type) {
            case UP:
                if (intake) {
                    manualVoltsIntake_v = MANUAL_HIGH_VOLTS;
                } else {
                    manualVoltsRoll_v = MANUAL_HIGH_VOLTS;
                }
                break;
            case DOWN:
                if (intake) {
                    manualVoltsIntake_v = -MANUAL_HIGH_VOLTS;
                } else {
                    manualVoltsRoll_v = -MANUAL_HIGH_VOLTS;
                }
                break;
            default:
                throw new IllegalArgumentException("invalid type: " + type);
        }

        setCommand(Command.MANUAL);
    }

    public void score(ScoreType score) {
        switch (score) {
            case LOW:
                setTargetAngle(SCORE_LOW_ROLL_DEG);
                break;
            case MED:
                setTargetAngle(SCORE_MED_ROLL_DEG);
                break;
            case HIGH:
                setTargetAngle(SCORE_HIGH_ROLL_DEG);
                break;
            default:
                throw new IllegalArgumentException("invalid type: " + score);
        }

        setCommand(Command.SCORE);
    }
}
