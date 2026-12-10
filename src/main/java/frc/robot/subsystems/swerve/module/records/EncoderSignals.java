package frc.robot.subsystems.swerve.module.records;

import frc.utils.angle2d.Angle2d;
import frc.robot.hardware.interfaces.InputSignal;
import org.wpilib.math.geometry.Rotation2d;

public record EncoderSignals(InputSignal<Angle2d> position) {}
