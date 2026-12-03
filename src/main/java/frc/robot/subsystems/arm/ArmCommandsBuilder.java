package frc.robot.subsystems.arm;

import frc.robot.subsystems.SubsystemCommandsBuilder;
import frc.utils.utilcommands.ExecuteEndCommand;
import frc.utils.utilcommands.InitExecuteCommand;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.RunCommand;
import org.wpilib.math.geometry.Rotation2d;

public class ArmCommandsBuilder implements SubsystemCommandsBuilder {

  private final Arm arm;

  protected ArmCommandsBuilder(Arm arm) {
    this.arm = arm;
  }

  public Command stayInPlace() {
    return arm.asSubsystemCommand(
        new InitExecuteCommand(arm::stayInPlace, () -> {}), "Stay in place");
  }

  public Command setPower(double power) {
    return arm.asSubsystemCommand(
        new RunCommand(() -> arm.setPower(power)), "Set power to: " + power);
  }

  public Command setPower(DoubleSupplier powerSupplier) {
    return arm.asSubsystemCommand(
        new RunCommand(() -> arm.setPower(powerSupplier.getAsDouble())), "Set power by supplier");
  }

  public Command setTargetPosition(Rotation2d target) {
    return arm.asSubsystemCommand(
        new InitExecuteCommand(() -> arm.setTargetPosition(target), () -> {}),
        "Set target position to: " + target);
  }

  public Command setTargetPosition(Supplier<Rotation2d> target) {
    return arm.asSubsystemCommand(
        new RunCommand(() -> arm.setTargetPosition(target.get())), "Set target with Supplier");
  }

  public Command setVoltage(Double voltage) {
    return arm.asSubsystemCommand(
        new RunCommand(() -> arm.setVoltage(voltage)), "Set voltage to: " + voltage);
  }

  public Command setVoltage(DoubleSupplier voltage) {
    return arm.asSubsystemCommand(
        new RunCommand(() -> arm.setVoltage(voltage.getAsDouble())), "Set voltage by supplier");
  }

  public Command setVoltageWithoutLimit(double voltage, BooleanSupplier isFinished) {
    return arm.asSubsystemCommand(
            new ExecuteEndCommand(
                () -> arm.setVoltageWithoutLimit(voltage), () -> arm.stayInPlace()),
            "Set voltage to: " + voltage + " without limits")
        .until(isFinished);
  }
}
