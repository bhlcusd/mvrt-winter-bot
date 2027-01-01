package frc.robot.application.superstructure;

import frc.robot.subsystems.SubsystemBase;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.intake.Intake;

import java.util.EnumSet;

import org.littletonrobotics.junction.Logger;

public class SS extends SubsystemBase<SS.Command> {

    public enum Flag {
        IDLE, // For semantics sake
        STOW,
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
        MANUAL_ROLL_DOWN,
        INTAKE,
        EXPEL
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
    private boolean doIntake;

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
        // Store flag states for each case for manual
        boolean extendHeld = has(Flag.MANUAL_EXTEND_DOWN) || has(Flag.MANUAL_EXTEND_UP);
        boolean rotateHeld = has(Flag.MANUAL_ROTATE_DOWN) || has(Flag.MANUAL_ROTATE_UP);
        boolean intakeHeld = has(Flag.MANUAL_INTAKE_DOWN) || has(Flag.MANUAL_INTAKE_UP);
        boolean rollHeld = has(Flag.MANUAL_ROLL_DOWN) || has(Flag.MANUAL_ROLL_UP);
        boolean armManualHeld = extendHeld || rotateHeld;
        boolean intakeManualHeld = intakeHeld || rollHeld;

        if (has(Flag.STOW)) {
            setCommand(Command.STOWING);
        } else if (extendHeld) {
            manual = has(Flag.MANUAL_EXTEND_DOWN) ? ManualType.DOWN : ManualType.UP;
            manualExtend = true;
            manualIntake = intakeHeld;
            setCommand(Command.MANUAL);
        } else if (rotateHeld) {
            manual = has(Flag.MANUAL_ROTATE_DOWN) ? ManualType.DOWN : ManualType.UP;
            manualExtend = false;
            manualIntake = intakeHeld;
            setCommand(Command.MANUAL);
        } else if (intakeHeld) {
            manual = has(Flag.MANUAL_INTAKE_DOWN) ? ManualType.DOWN : ManualType.UP;
            manualIntake = true;
            setCommand(Command.MANUAL);
        } else if (rollHeld) {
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
        } else if (has(Flag.INTAKE)) {
            doIntake = true;
        } else if (has(Flag.EXPEL)) {
            doIntake = false;
        } else {
            setCommand(Command.IDLE);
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
                if (armManualHeld) {
                    arm.manual(manual, manualExtend);
                } else {
                    arm.idle();
                }
                
                if (intakeManualHeld) {
                    intake.manual(manual, manualIntake);
                } else {
                    intake.idle();
                }
                break;
            case SCORING:
                arm.score(score);
                intake.score(score, doIntake);
                break;
            default:
                throw new IllegalArgumentException("invalid command: " + getCommand());
        }
    }

    @Override
    public void outputPeriodic() {
        String[] active = flags.stream().map(Enum::name).toArray(String[]::new);
        Logger.recordOutput(scope() + "/Flags", active);
        Logger.recordOutput(scope() + "/doIntake", doIntake);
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
