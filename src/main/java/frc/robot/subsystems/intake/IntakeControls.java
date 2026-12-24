package frc.robot.subsystems.intake;

import static frc.robot.subsystems.intake.IntakeConstants.*;
import frc.robot.devices.controller.OI;
import frc.robot.util.Controls;

public class IntakeControls extends Controls {
    private Intake intake;

    public void update() {
        if (OI.DR.getAButton()) {
            intake.travelTo(BUTTON_A_ANGLE_DEG);
        }
        
        if (OI.DR.getBButton()) {
            intake.travelTo(STOW_ANGLE_DEG);
        }
    }
}
