package frc.robot.subsystems.roller;

import frc.robot.hardware.interfaces.InputSignal;
import frc.utils.angle2d.Angle2d;

public record RollerSignals(
    InputSignal<Double> voltage,
    InputSignal<Double> statorCurrent,
    InputSignal<Angle2d> velocity,
    InputSignal<Angle2d> position) {}
