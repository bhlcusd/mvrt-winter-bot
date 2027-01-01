package frc.robot.application.superstructure;

import frc.robot.subsystems.SubsystemBase;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.intake.Intake;

import java.util.EnumSet;

import org.littletonrobotics.junction.Logger;

public class SS extends SubsystemBase<SS.Command> {

    public enum Flag {
        SCORE_LOW,
        SCORE_MED,
        SCORE_HIGH,
        MANUAL_EXTEND_UP,
        MANUAL_EXTEND_DOWN,
        MANUAL_ROTATE_UP,
        MANUAL_ROTATE_DOWN,
        MANUAL_INTAKE_UP,
        MANUAL_INTAKE_DOWN,
        MANUAL_ROLL_UP,
        MANUAL_ROLL_DOWN
    }

    public enum Command {
        IDLE,
        STOWING,
        MANUAL,
        SCORING
    }

    /// Holds the preferred state for manual operation. Subsystems should accept this in their manual() or equivalent methods.
    public enum ManualType {
        UP,
        DOWN
    }

    /// Holds the preferred state for scoring. Subsystems should accept this in their score() or equivalent methods.
    public enum ScoreType {
        HIGH,
        MED,
        LOW
    }

    private static SS instance;

    private final EnumSet<Flag> flags = EnumSet.noneOf(Flag.class);

    private final Arm arm;
    private final Intake intake;

    private ManualType manual;
    private boolean manualExtend;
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

        arm = Arm.getInstance();
        intake = Intake.getInstance();

        setCommand(Command.IDLE);
    }

    @Override
    public void inputPeriodic() {
        
    }

    @Override
    public void handle() {
        if (has(Flag.MANUAL_EXTEND_DOWN) || has(Flag.MANUAL_EXTEND_UP)) {
            manual = has(Flag.MANUAL_EXTEND_DOWN) ? ManualType.DOWN : ManualType.UP;
            manualExtend = true;
            setCommand(Command.MANUAL);
        } else if (has(Flag.MANUAL_ROTATE_DOWN) || has(Flag.MANUAL_ROTATE_UP)) {
            manual = has(Flag.MANUAL_ROTATE_DOWN) ? ManualType.DOWN : ManualType.UP;
            manualExtend = false;
            setCommand(Command.MANUAL);
        } if (has(Flag.MANUAL_INTAKE_DOWN) || has(Flag.MANUAL_INTAKE_UP)) {
            manual = has(Flag.MANUAL_INTAKE_DOWN) ? ManualType.DOWN : ManualType.UP;
            manualIntake = true;
            setCommand(Command.MANUAL);
        } else if (has(Flag.MANUAL_ROLL_DOWN) || has(Flag.MANUAL_ROLL_UP)) {
            manual = has(Flag.MANUAL_ROLL_DOWN) ? ManualType.DOWN : ManualType.UP;
            manualIntake = false;
            setCommand(Command.MANUAL);
        } else if (has(Flag.SCORE_LOW) || has(Flag.SCORE_MED) || has(Flag.SCORE_HIGH)) {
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
                arm.idle();
                intake.idle();
                break;
            case STOWING:
                arm.stow();
                intake.stow();
                break;
            case MANUAL:
                arm.manual(manual, manualExtend);
                intake.manual(manual, manualIntake);
                break;
            case SCORING:
                arm.score(score);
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
