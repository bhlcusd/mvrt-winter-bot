package frc.robot.subsystems.intake;

import frc.robot.application.superstructure.SS.ManualType;
import frc.robot.application.superstructure.SS.ScoreType;
import frc.robot.devices.controller.OI;
import frc.robot.util.Controls;

public class IntakeControls implements Controls {
	
	private Intake intake;
	private ManualType manual;
	private boolean manualIntake;
	private int score;

	public IntakeControls(Intake intake) {
		this.intake = intake;
		this.manual = ManualType.DOWN;
	}

	@Override
	public void init() {
		// Nothing to do.
	}

	@Override
	public void update() {
		if (OI.DR.getAButtonPressed()) {
			if (intake.isIntaking()) {
				intake.stopIntake();
			} else {
				intake.startIntake();
			}
		}

		if (OI.DR.getBButtonPressed()) {
			manual = manual == ManualType.DOWN ? ManualType.UP : ManualType.DOWN;
			intake.manual(manual, manualIntake);
		}

		if (OI.DR.getYButtonPressed()) {
			manualIntake = !manualIntake;
		}

		if (OI.DR.getXButtonPressed()) {
			score = (score + 1) % ScoreType.values().length;
			intake.score(ScoreType.values()[score]);
		}
	}
}
