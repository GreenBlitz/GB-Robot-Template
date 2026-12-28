package frc.robot.subsystems.led;

import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;

public class LEDCommandsBuilder {

	private final LED led;

	protected LEDCommandsBuilder(LED led) {
		this.led = led;
	}

	public Command setNonEffectPattern(LEDPattern pattern) {
		return led.asSubsystemCommand(new InstantCommand(() -> led.setNonEffectPattern(pattern)), "Set generic LED pattern");
	}

	public Command setSolidColor(Color color) {
		return led.asSubsystemCommand(new InstantCommand(() -> led.setNonEffectPattern(LEDPattern.solid(color))), "Set solid LED color");
	}

	public Command setTwoAlternatingColors(Color a, Color b) {
		return led.asSubsystemCommand(new InstantCommand(() -> led.setAlternatingColors(a, b)), "Set Alternating Led Pattern");
	}

	public Command setRainbowGradient() {
		return led.asSubsystemCommand(
			new InstantCommand(() -> led.setNonEffectPattern(LEDPattern.rainbow(LED.ledConstants.SATURATION(), LED.ledConstants.VALUE()))),
			"Set Rainbow LED Pattern"
		);
	}

	public Command enableBlink(Time timeBetweenBlinksSeconds) {
		return led.asSubsystemCommand(

			new InstantCommand(() -> {
				led.setTimeBetweenBlinksSeconds(timeBetweenBlinksSeconds);
				led.blinkWithCurrentPattern();
			})

			,
			"Enable LED Blink"
		);
	}

	public Command enableBlink() {
		return enableBlink(LED.ledConstants.DEFAULT_TIME_BETWEEN_BLINKS());
	}

	public Command disableBlinkOrScroll() {
		return led.asSubsystemCommand(new InstantCommand(() -> led.disableEffect()), "Disable LED Blink");
	}

	public Command enableScroll() {
		return enableScroll(LED.ledConstants.SCROLL_SPEED_PER_METER_PER_SECOND());
	}

	public Command enableScroll(LinearVelocity metersPerSecondVelocity) {
		return led.asSubsystemCommand(new InstantCommand(() -> {
			LED.metersPerSecondScrollSpeed = metersPerSecondVelocity;
			led.enableScroll();
		}), "Enable LED Scroll");
	}

}
