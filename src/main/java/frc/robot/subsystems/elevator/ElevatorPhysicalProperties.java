package frc.robot.subsystems.elevator;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import org.littletonrobotics.junction.Logger;

public record ElevatorPhysicalProperties(
	Rotation2d motorMinPosition,
	Rotation2d motorMaxPosition,
	Distance elevatorHeight,
	Distance elevatorMinHeight
) {

	public Rotation2d convertFractionalHeightToMotorPosition(double fractionalHeight) {
		return Rotation2d.fromDegrees(motorMaxPosition.getDegrees()*fractionalHeight + motorMinPosition.getDegrees()*(1 - fractionalHeight));
	}

	public double convertMotorPositionToFractionalHeight(Rotation2d motorPosition) {
		return (motorPosition.getDegrees()-motorPosition.getDegrees()) / (motorMaxPosition.getDegrees()-motorMinPosition.getDegrees());
	}

	public double convertPhysicalHeightToFractionalHeight(Distance physicalHeight) {
		return physicalHeight.div(elevatorHeight).magnitude();
	}

	public Distance convertFractionalHeightToPhysicalHeight(double fractionalHeight) {
		return elevatorHeight.times(fractionalHeight);
	}

	public Rotation2d convertPhysicalHeightToMotorPosition(Distance physicalHeight) {
		return convertFractionalHeightToMotorPosition(convertPhysicalHeightToFractionalHeight(physicalHeight));
	}

	public Distance convertMotorPositionToPhysicalHeight(Rotation2d motorPosition) {
		return convertFractionalHeightToPhysicalHeight(convertMotorPositionToFractionalHeight(motorPosition));
	}

	public Rotation2d convertFractionalDisplacementToMotorRotation(double fractionalDisplacement) {
		return Rotation2d.fromDegrees((motorMaxPosition.getDegrees()-motorMinPosition.getDegrees())*fractionalDisplacement);
	}

	public double convertMotorRotationToFractionalDisplacement(Rotation2d motorRotation) {
		return (motorMaxPosition.getDegrees()-motorMinPosition.getDegrees()) / motorRotation.getDegrees();
	}

	public Distance convertMotorRotationToPhysicalDisplacement(Rotation2d motorRotation) {
		return convertFractionalHeightToPhysicalHeight(convertMotorRotationToFractionalDisplacement(motorRotation));
	}

	public double getFractionalHeight(ElevatorMeasure measure) {
		return switch (measure.measureType) {
			case FRACTIONAL_DISTANCE -> measure.value;
			case PHYSICAL_DISTANCE_CM -> convertPhysicalHeightToFractionalHeight(Units.Centimeter.of(measure.value));
			case MOTOR_DISPLACEMENT_ROTATIONS -> convertMotorRotationToFractionalDisplacement(Rotation2d.fromRotations(measure.value));
		};
	}

	public Distance getPhysicalHeight(ElevatorMeasure measure) {
		return switch (measure.measureType) {
			case FRACTIONAL_DISTANCE -> elevatorHeight.times(measure.value);
			case PHYSICAL_DISTANCE_CM -> Units.Centimeter.of(measure.value);
			case MOTOR_DISPLACEMENT_ROTATIONS -> convertMotorRotationToPhysicalDisplacement(Rotation2d.fromRotations(measure.value));
		};
	}


}
