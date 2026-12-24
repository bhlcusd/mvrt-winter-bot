package frc.robot.subsystems.arm;

import static frc.robot.subsystems.arm.ArmConstants.*;
import frc.robot.devices.controller.OI;
import frc.robot.util.Controls;

public class ArmControls extends Controls {
    private Arm arm;

    public void update() {
        if(OI.DR.getXButton()) {
            arm.goToAngle(BUTTON_X_ANGLE_deg);
        }
        if(OI.DR.getYButton()) {
            arm.goToAngle(STOW_ANGLE);
        }
        if(OI.DR.getRightTriggerAxis() > TRIGGER_THRESHOLD) {
            arm.goToLength(TRIGGER_LENGTH);
        }
        if(OI.DR.getLeftTriggerAxis() > TRIGGER_THRESHOLD) {
            arm.goToLength(DEFAULT_LENGTH);
        }
    }
}
