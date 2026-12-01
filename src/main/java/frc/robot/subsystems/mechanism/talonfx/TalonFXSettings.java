package frc.robot.subsystems.mechanism.talonfx;

// ---- Settings only TalonFX understands ----

import com.ctre.phoenix6.configs.FeedbackConfigs;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.hardware.phoenix6.motors.TalonFXFollowerConfig;

public interface TalonFXSettings<SELF extends TalonFXSettings<SELF>> {

	SELF withStatorCurrentLimit(double currentLimit);

	/** Takes precedence over withGearRatio(...). Use it for fused sensors or a separate rotor-to-sensor ratio. */
	SELF withFeedbackConfigs(FeedbackConfigs feedbackConfigs);

	SELF withTalonFXFollowerConfig(TalonFXFollowerConfig followerConfig);

	SELF withSignalsFrequency(double signalsFrequency);

	SELF withArbitraryFeedForward(double arbitraryFeedForward);

	SELF withForwardSoftwareLimit(Rotation2d forwardSoftwareLimit);

	SELF withReverseSoftwareLimit(Rotation2d reverseSoftwareLimit);

	SELF withContinuousWrap();

}
