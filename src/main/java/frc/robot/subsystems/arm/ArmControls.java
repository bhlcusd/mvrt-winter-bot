package frc.robot.subsystems.arm;

import frc.robot.application.superstructure.SS.ManualType;
import frc.robot.application.superstructure.SS.ScoreType;
import frc.robot.devices.controller.OI;
import frc.robot.util.Controls;

public class ArmControls implements Controls {
    private Arm arm;
    private ManualType manual;
    private boolean manualExtend;

    public ArmControls(Arm arm) {
        this.arm = arm;
    }

    @Override
    public void init() {
        // Nothing to do.
    }

    @Override
    public void update() {
        if (OI.DR.getAButtonPressed()) {
            arm.score(ScoreType.MED);
        }

        if (OI.DR.getBButtonPressed()) {
            arm.score(ScoreType.LOW);
        }

        if (OI.DR.getYButtonPressed()) {
            arm.score(ScoreType.HIGH);
        }

        if (OI.DR.getXButtonPressed()) {
            manual = manual == ManualType.DOWN ? ManualType.UP : ManualType.DOWN;
            arm.manual(manual, manualExtend);
        }

        if (OI.DR.getRightBumperButtonPressed()) {
            manualExtend = !manualExtend;
        }
    }
}
