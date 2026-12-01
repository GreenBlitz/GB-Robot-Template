package frc.robot.subsystems.roller;

import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.hardware.interfaces.InputSignal;

public record RollerSignals(
	InputSignal<Double> voltage,
	InputSignal<Double> statorCurrent,
	InputSignal<Rotation2d> velocity,
	InputSignal<Rotation2d> position
) {}
