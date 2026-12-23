package frc.robot.subsystems.elevator;

import edu.wpi.first.math.MathUtil;
import frc.robot.hardware.interfaces.*;
import frc.robot.subsystems.GBSubsystem;
import frc.utils.Conversions;
import frc.utils.angle2d.Angle2d;
import org.littletonrobotics.junction.Logger;

public class Elevator extends GBSubsystem {

    private final ControllableMotor motor;
    private final ElevatorMotorSignals signals;
    private final IDynamicMotionMagicRequest positionRequest;
    private final IRequest<Double> voltageRequest;
    private final ElevatorCommandsBuilder commandsBuilder;
    private final ElevatorInputsAutoLogged inputs;
    private double targetPositionMeters;

    public Elevator(
            String logPath,
            ControllableMotor motor,
            ElevatorMotorSignals signals,
            IDynamicMotionMagicRequest positionRequest,
            IRequest<Double> voltageRequest
    ) {
        super(logPath);
        this.motor = motor;
        this.signals = signals;
        this.inputs = new ElevatorInputsAutoLogged();
        this.positionRequest = positionRequest;
        this.voltageRequest = voltageRequest;
        this.commandsBuilder = new ElevatorCommandsBuilder(this);
        resetMotors(ElevatorConstants.MINIMUM_HEIGHT_METERS);
        periodic();
        subsystemPeriodic();
        setDefaultCommand(getCommandsBuilder().stayInPlace());
    }


    public ElevatorCommandsBuilder getCommandsBuilder() {
        return commandsBuilder;
    }

    public double getElevatorPositionMeters() {
        return convertRotationsToMeters(signals.position().getLatestValue());
    }

    @Override
    protected void subsystemPeriodic() {
        motor.updateSimulation();
        updateInputs();
    }

    public void updateInputs() {
        motor.updateInputs();
        inputs.data = new ElevatorInputs.ElevatorData(
                signals.position().getAndUpdateValue().getRadians(),
                signals.voltageSignal().getAndUpdateValue(),
                getElevatorPositionMeters(),
                targetPositionMeters
        );
        Logger.processInputs(getLogPath(), inputs);
    }

    public void resetMotors(double positionMeters) {
        Angle2d convertedPosition = convertMetersToRotations(positionMeters);
        motor.resetPosition(convertedPosition);
    }

    public void setBrake(boolean brake) {
        motor.setBrake(brake);
    }

    protected void stop() {
        motor.stop();
    }

    protected void setPower(double power) {
        motor.setPower(power);
    }

    protected void setVoltage(double voltage) {
        motor.applyRequest(voltageRequest.withSetPoint(voltage));
    }

    protected void setTargetPositionMeters(double targetPositionMeters) {
        setTargetPositionMeters(
                targetPositionMeters,
                ElevatorConstants.CRUISE_VELOCITY_METERS_PER_SECOND,
                ElevatorConstants.ACCELERATION_METERS_PER_SECOND_SQUARED
        );
    }

    protected void setTargetPositionMeters(
            double targetPositionMeters,
            double maxVelocityMetersPerSecond,
            double maxAccelerationMetersPerSecondSquared
    ) {
        this.targetPositionMeters = targetPositionMeters;
        Angle2d targetPosition = convertMetersToRotations(targetPositionMeters);
        Angle2d maxVelocityRotation2dPerSecond = convertMetersToRotations(maxVelocityMetersPerSecond);
        Angle2d maxAccelerationRotation2dPerSecond = convertMetersToRotations(maxAccelerationMetersPerSecondSquared);
        motor.applyRequest(
                positionRequest.withSetPoint(targetPosition)
                        .withMaxVelocityAPS(maxVelocityRotation2dPerSecond)
                        .withMaxAccelerationAPSSquared(maxAccelerationRotation2dPerSecond)
        );
    }

    protected void stayInPlace() {
        setTargetPositionMeters(getElevatorPositionMeters());
    }

    public boolean isAtPosition(double positionMeters, double toleranceMeters) {
        return MathUtil.isNear(positionMeters, getElevatorPositionMeters(), toleranceMeters);
    }

    public boolean isPastPosition(double positionMeters) {
        return getElevatorPositionMeters() > positionMeters;
    }

    private boolean shouldResetByMinimumPosition() {
        return getElevatorPositionMeters() < ElevatorConstants.MINIMUM_HEIGHT_METERS;
    }

    public static double convertRotationsToMeters(Angle2d position) {
        return Conversions.angleToDistance(position, ElevatorConstants.DRUM_DIAMETER_METERS);
    }

    public static Angle2d convertMetersToRotations(double meters) {
        return Conversions.distanceToAngle(meters, ElevatorConstants.DRUM_DIAMETER_METERS);
    }

    public void applyFeedForwardRequest(IFeedForwardRequest request){
        motor.applyRequest(request);
    }

    public void applyMotionMagicRequest(IMotionMagicRequest request){
        motor.applyRequest(request);
    }

}
