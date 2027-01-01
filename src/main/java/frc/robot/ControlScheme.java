package frc.robot;

import frc.robot.application.superstructure.SS;
import frc.robot.application.superstructure.SS.Flag;
import frc.robot.devices.controller.OI;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.PathingMode;
import frc.robot.subsystems.drive.PathingOverride;
import frc.robot.subsystems.drive.SwerveInput;
import frc.robot.util.Controls;
import frc.robot.util.Util;

public class ControlScheme implements Controls {
    private static final double ROTATION_INPUT_SCALE = 0.5;
    private static final int GYRO_ZERO_POV_deg = 180;
    private static final double TRACKING_TRIGGER_THRESHOLD = 0.5;

    private final SS ss;
    private final Drive drive;

    private boolean extendUp;
    private boolean rotateUp;
    private boolean intakeUp;
    private boolean rollUp;

    public ControlScheme(SS ss, Drive drive) {
        super();
        this.ss = ss;
        this.drive = drive;
    }

    public void init() {
        drive.setCommand(PathingMode.FIELD_RELATIVE);
        drive.setOverride(PathingOverride.NONE);
        drive.setInput(new SwerveInput(0, 0, 0));

        for (Flag flag : Flag.values()) {
            ss.set(flag, false);
        }

        System.out.println("Controls initialized");
    }

    public void update() {
        double x_ = OI.deadband(-OI.DR.getLeftY());
        double y_ = OI.deadband(-OI.DR.getLeftX());
        double w_ = ROTATION_INPUT_SCALE * -Util.sqInput(OI.deadband(OI.DR.getRightX()));
        double throttle = Util.sqInput(
                1.0 - OI.deadband(Math.max(OI.DR.getLeftTriggerAxis(), OI.DR.getRightTriggerAxis())));

        if (OI.DR.getPOV() == GYRO_ZERO_POV_deg) {
            drive.zeroGyro();
        }
        drive.setInput(new SwerveInput(x_, y_, w_, throttle));

        if (OI.DR.getRightTriggerAxis() > TRACKING_TRIGGER_THRESHOLD) {
            drive.setOverride(PathingOverride.TRACKING);
        } else {
            drive.setOverride(PathingOverride.NONE);
        }

        ss.set(Flag.STOW, OI.DR.getAButton());
        ss.set(Flag.SCORE_LOW, OI.DR.getXButton());
        ss.set(Flag.SCORE_MED, OI.DR.getBButton());
        ss.set(Flag.SCORE_HIGH, OI.DR.getYButton());

        // Manual boolean toggling
        if (OI.DR.getLeftBumperButtonPressed()) {
            extendUp = !extendUp;
        }

        if (OI.DR.getRightBumperButtonPressed()) {
            rotateUp = !rotateUp;
        }

        if (OI.DR.getBackButtonPressed()) {
            intakeUp = !intakeUp;
        }

        if (OI.DR.getStartButtonPressed()) {
            rollUp = !rollUp;
        }

        // Manual control flags (controlled by counters for extend, rotate, intake, and roll)
        ss.set(Flag.MANUAL_EXTEND_UP, extendUp);
        ss.set(Flag.MANUAL_EXTEND_DOWN, !extendUp);
        ss.set(Flag.MANUAL_ROTATE_UP, rotateUp);
        ss.set(Flag.MANUAL_ROTATE_DOWN, !rotateUp);
        ss.set(Flag.MANUAL_INTAKE_UP, intakeUp);
        ss.set(Flag.MANUAL_INTAKE_DOWN, !intakeUp);
        ss.set(Flag.MANUAL_ROLL_UP, rollUp);
        ss.set(Flag.MANUAL_ROLL_DOWN, !rollUp);
    }
}
