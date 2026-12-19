package frc.robot.subsystems.elevator;

import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.hardware.interfaces.InputSignal;
import frc.utils.angle2d.Angle2d;

public record ElevatorMotorSignals(InputSignal<Angle2d> positionSignal, InputSignal<Double> voltageSignal, InputSignal<?>... otherSignals) {}
