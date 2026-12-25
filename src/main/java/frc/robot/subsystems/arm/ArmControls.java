package frc.robot.subsystems.arm;

import frc.robot.devices.controller.OI;
import frc.robot.util.Controls;

import static frc.robot.subsystems.arm.ArmConstants.*;

public class ArmControls extends Controls {
    private Arm arm;

    public void update() {
        if (OI.DR.getXButton()) {
            arm.rotateTo(BUTTON_X_ANGLE_DEG);
        }
        if (OI.DR.getYButton()) {
            arm.rotateTo(STOW_ANGLE_DEG);
        }
        if (OI.DR.getRightTriggerAxis() > TRIGGER_THRESHOLD) {
            arm.extendTo(TRIGGER_LENGTH_M);
        }
        if (OI.DR.getLeftTriggerAxis() > TRIGGER_THRESHOLD) {
            arm.extendTo(DEFAULT_LENGTH_M);
        }
    }
}
