package frc.robot.statemachine.shooterstatehandler;

import frc.utils.angle2d.Angle2d;

import edu.wpi.first.math.geometry.Translation2d;

public record ShootingParams(
	Angle2d targetFlywheelVelocityAPS,
	Angle2d targetHoodPosition,
	Angle2d targetTurretPosition,
	Angle2d targetTurretVelocityAPS,
	Translation2d predictedTurretPoseWhenBallLands,
	Translation2d targetLandingPosition
) {}
