package frc.robot.poseestimator;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.Kinematics;
import edu.wpi.first.math.kinematics.Odometry;
import frc.utils.angle2d.Angle2d;
import frc.utils.pose.PoseUtil;

import java.util.function.Supplier;

public class SlopedOdometry<T> extends Odometry<T> {
    private final Kinematics<?, T> m_kinematics;
    private Pose2d m_poseMeters;

    private Rotation2d m_gyroOffset;
    private Rotation2d m_previousAngle;
    private final Supplier<Angle2d> imuOffsetSupplier;
    private final Supplier<Rotation3d> imuOrientationSupplier;

    private final T m_previousWheelPositions;
    public SlopedOdometry(
            Kinematics<?, T> kinematics,
            Rotation2d gyroAngle,
            T wheelPositions,
            Pose2d initialPoseMeters,
            Supplier<Angle2d> imuOffsetSupplier,
            Supplier<Rotation3d> imuOrientationSupplier) {
        super(kinematics, gyroAngle, wheelPositions, initialPoseMeters);
        m_kinematics = kinematics;
        m_poseMeters = initialPoseMeters;
        m_gyroOffset = gyroAngle.unaryMinus().rotateBy(m_poseMeters.getRotation());
        m_previousAngle = m_poseMeters.getRotation();
        m_previousWheelPositions = m_kinematics.copy(wheelPositions);
        this.imuOffsetSupplier = imuOffsetSupplier;
        this.imuOrientationSupplier = imuOrientationSupplier;
    }

    @Override
    public void resetPosition(Rotation2d gyroAngle, T wheelPositions, Pose2d poseMeters) {
        m_poseMeters = poseMeters;
        m_previousAngle = m_poseMeters.getRotation();
        m_gyroOffset = gyroAngle.unaryMinus().rotateBy(m_poseMeters.getRotation());
        m_kinematics.copyInto(wheelPositions, m_previousWheelPositions);
    }

    @Override
    public void resetPose(Pose2d poseMeters) {
        m_gyroOffset =
                m_gyroOffset
                        .rotateBy(m_poseMeters.getRotation().unaryMinus())
                        .rotateBy(poseMeters.getRotation());
        m_poseMeters = poseMeters;
        m_previousAngle = m_poseMeters.getRotation();
    }

    @Override
    public void resetTranslation(Translation2d translation) {
        m_poseMeters = new Pose2d(translation, m_poseMeters.getRotation());
    }

    @Override
    public void resetRotation(Rotation2d rotation) {
        m_gyroOffset =
                m_gyroOffset.rotateBy(m_poseMeters.getRotation().unaryMinus()).rotateBy(rotation);
        m_poseMeters = new Pose2d(m_poseMeters.getTranslation(), rotation);
        m_previousAngle = m_poseMeters.getRotation();
    }

    @Override
    public Pose2d getPoseMeters() {
        return m_poseMeters;
    }

    @Override
    public Pose2d update(Rotation2d gyroAngle, T wheelPositions) {
        var angle = gyroAngle.rotateBy(m_gyroOffset);

        var twist = m_kinematics.toTwist2d(m_previousWheelPositions, wheelPositions);
        twist.dtheta = angle.minus(m_previousAngle).getRadians();
        twist = PoseUtil.fixOdometryTwistToSlope(imuOrientationSupplier.get(),imuOffsetSupplier.get(),twist);

        var newPose = m_poseMeters.exp(twist);

        m_kinematics.copyInto(wheelPositions, m_previousWheelPositions);
        m_previousAngle = angle;
        m_poseMeters = new Pose2d(newPose.getTranslation(), angle);

        return m_poseMeters;
    }


}
