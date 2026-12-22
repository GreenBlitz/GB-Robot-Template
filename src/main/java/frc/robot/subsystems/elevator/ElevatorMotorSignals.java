package frc.robot.subsystems.elevator;

import frc.robot.hardware.interfaces.InputSignal;
import frc.utils.angle2d.Angle2d;

import java.util.Currency;

public record ElevatorMotorSignals(
        InputSignal<Angle2d>position,
        InputSignal<Angle2d> velocity,
        InputSignal<Double> current,
        InputSignal<Double> voltageSignal) {}
