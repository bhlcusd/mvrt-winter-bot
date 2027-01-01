package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color8Bit;

import static frc.robot.subsystems.arm.ArmConstants.*;

public class Arm2d {
	
	private final String name;
	private final LoggedMechanism2d mech;
	private final LoggedMechanismLigament2d arm;

	public Arm2d(String name, Color8Bit color) {
		this.name = name;

		this.mech = new LoggedMechanism2d(VISUALIZER_WIDTH, VISUALIZER_HEIGHT);
		LoggedMechanismRoot2d root = mech.getRoot("ArmRoot", VISUALIZER_WIDTH / 2, VISUALIZER_HEIGHT / 2);
		this.arm = root.append(new LoggedMechanismLigament2d("Arm", ARM_LENGTH, ARM_ANGLE, LINE_WIDTH, color));
	}

	public void setArmAngle(double angle) {
		arm.setAngle(angle);
	}

	public void setArmLength(double length) {
		arm.setLength(length);
	}

	public void periodic() {
		SmartDashboard.putData(name, mech);
		Logger.recordOutput(name, mech);
	}
}
