package frc.robot.application.superstructure;

import frc.robot.subsystems.SubsystemBase;
import frc.robot.subsystems.intake.Intake;

import java.util.EnumSet;

import org.littletonrobotics.junction.Logger;

public class SS extends SubsystemBase<SS.Command> {

    public enum Flag {
        SCORE_LOW,
        SCORE_MED,
        SCORE_HIGH,
        MANUAL_INTAKE_UP,
        MANUAL_INTAKE_DOWN,
        MANUAL_ROLL_UP,
        MANUAL_ROLL_DOWN
    }

    public enum Command {
        IDLE,
        MANUAL,
        STOWING,
        SCORING
    }

    public enum ManualType {
        UP,
        DOWN
    }

    public enum ScoreType {
        LOW,
        MED,
        HIGH
    }

    private static SS instance;

    private final EnumSet<Flag> flags = EnumSet.noneOf(Flag.class);

    private final Intake intake;

    private ManualType manual;
    private boolean manualIntake;
    private ScoreType score;

    public static SS getInstance() {
        if (instance == null) {
            instance = new SS();
        }
        return instance;
    }

    private SS() {
        super("Superstructure");

        intake = Intake.getInstance();

        setCommand(Command.IDLE);
    }

    @Override
    public void inputPeriodic() {
        
    }

    @Override
    public void handle() {
        if (has(Flag.MANUAL_INTAKE_DOWN) || has(Flag.MANUAL_INTAKE_UP)) {
            manual = has(Flag.MANUAL_INTAKE_DOWN) ? ManualType.DOWN : ManualType.UP;
            manualIntake = true;
            setCommand(Command.MANUAL);
        } else if (has(Flag.MANUAL_ROLL_DOWN) || has(Flag.MANUAL_ROLL_UP)) {
            manual = has(Flag.MANUAL_ROLL_DOWN) ? ManualType.DOWN : ManualType.UP;
            manualIntake = false;
            setCommand(Command.MANUAL);
        } else if (has(Flag.SCORE_HIGH) || has(Flag.SCORE_MED) || has(Flag.SCORE_LOW)) {
            if (has(Flag.SCORE_HIGH)) {
                score = ScoreType.HIGH;
            } else if (has(Flag.SCORE_MED)) {
                score = ScoreType.MED;
            } else if (has(Flag.SCORE_LOW)) {
                score = ScoreType.LOW;
            }

            setCommand(Command.SCORING);
        } else {
            setCommand(Command.STOWING);
        }

        switch (getCommand()) {
            case IDLE:
                intake.idle();
                break;
            case STOWING:
                intake.stow();
                break;
            case MANUAL:
                intake.manual(manual, manualIntake);
                break;
            case SCORING:
                intake.score(score);
                break;
            default:
                throw new IllegalArgumentException("invalid command: " + getCommand());
        }
    }

    @Override
    public void outputPeriodic() {
        String[] active = flags.stream().map(Enum::name).toArray(String[]::new);
        Logger.recordOutput(scope() + "/Flags", active);
    }

    // Flags

    public void enable(Flag flag) {
        flags.add(flag);
    }

    public void disable(Flag flag) {
        flags.remove(flag);
    }

    public void set(Flag flag, boolean active) {
        if (active) {
            flags.add(flag);
        } else {
            flags.remove(flag);
        }
    }

    public void toggle(Flag flag) {
        set(flag, !has(flag));
    }

    public boolean has(Flag flag) {
        return flags.contains(flag);
    }
}
