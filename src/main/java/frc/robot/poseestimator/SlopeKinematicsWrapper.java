package frc.robot.poseestimator;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.*;
import frc.utils.angle2d.Angle2d;

import java.util.Arrays;
import java.util.function.Supplier;

public class SlopeKinematicsWrapper extends SlopeKinematics implements Kinematics<SwerveModuleState[], SwerveModulePosition[]> {
    private final SwerveDriveKinematics kinematics;
    private Rotation3d lastImuPosition;

    public void updateImuPosition(){
        this.lastImuPosition=imuPositionSupplier.get();
    }

    public SlopeKinematicsWrapper(Translation3d[] modulePositions, Supplier<Angle2d> imuOffsetSupplier, Supplier<Rotation3d> imuPositionSupplier) {
        super(modulePositions);
        this.imuOffsetSupplier = imuOffsetSupplier;
        this.imuPositionSupplier = imuPositionSupplier;
        Translation2d[] modulePositions2d = new Translation2d[modulePositions.length];
        for (int i = 0; i < modulePositions.length; i++) {
            modulePositions2d[i]=modulePositions[i].toTranslation2d();
        }
        kinematics=new SwerveDriveKinematics(modulePositions2d);
        updateImuPosition();
    }

    @Override
    public ChassisSpeeds toChassisSpeeds(SwerveModuleState[] wheelSpeeds) {
        return kinematics.toChassisSpeeds(wheelSpeeds);
    }

    @Override
    public SwerveModuleState[] toWheelSpeeds(ChassisSpeeds chassisSpeeds) {
        return kinematics.toWheelSpeeds(chassisSpeeds);
    }

    @Override
    public Twist2d toTwist2d(SwerveModulePosition[] start, SwerveModulePosition[] end) {
        if (start.length != end.length) {
            throw new IllegalArgumentException("Inconsistent number of modules!");
        }
        var newPositions = new SwerveModulePosition[start.length];
        for (int i = 0; i < start.length; i++) {
            newPositions[i] =
                    new SwerveModulePosition(end[i].distanceMeters - start[i].distanceMeters, start[i].angle);
        }
        return toTwist2d(newPositions);
    }

    private final Supplier<Angle2d> imuOffsetSupplier;
    private final Supplier<Rotation3d> imuPositionSupplier;

    public Twist2d toTwist2d(SwerveModulePosition[] moduleDeltas){
        Twist2d ret = toTwist(moduleDeltas,imuOffsetSupplier.get(),lastImuPosition,imuPositionSupplier.get());
        updateImuPosition();
        return ret;
    }

    @Override
    public SwerveModulePosition[] copy(SwerveModulePosition[] positions) {
        return kinematics.copy(positions);
    }

    @Override
    public void copyInto(SwerveModulePosition[] positions, SwerveModulePosition[] output) {
        kinematics.copyInto(positions, output);
    }

    @Override
    public SwerveModulePosition[] interpolate(SwerveModulePosition[] startValue, SwerveModulePosition[] endValue, double t) {
        return kinematics.interpolate(startValue, endValue, t);
    }
}
