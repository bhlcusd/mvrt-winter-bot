package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color8Bit;

import static frc.robot.subsystems.intake.IntakeConstants.*;

public class Intake2d {
	
	private final String name;
	private final LoggedMechanism2d mech;
	private final LoggedMechanismLigament2d intake;
	private final LoggedMechanismLigament2d roll;

	public Intake2d(String name, Color8Bit color) {
		this.name = name;

		this.mech = new LoggedMechanism2d(VISUALIZER_WIDTH, VISUALIZER_HEIGHT);
		LoggedMechanismRoot2d root = mech.getRoot("IntakeRoot", VISUALIZER_WIDTH / 4, VISUALIZER_HEIGHT * 3 / 4);

		this.intake = root.append(new LoggedMechanismLigament2d("Intake", INTAKE_LENGTH, INTAKE_ANGLE, LINE_WIDTH, color));
		this.roll = root.append(new LoggedMechanismLigament2d("Roll", ROLL_LENGTH, ROLL_ANGLE, LINE_WIDTH, color));
	}

	public void setIntakeAngle(double angle) {
		intake.setAngle(angle);
	}

	public void setRollAngle(double angle) {
		roll.setAngle(angle);
	}

	public void periodic() {
		SmartDashboard.putData(name, mech);
		Logger.recordOutput(name, mech);
	}
}
