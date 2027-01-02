package frc.robot.poseestimator;

import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.numbers.N3;
import frc.utils.angle2d.Angle2d;
import frc.utils.pose.PoseUtil;
import org.ejml.simple.SimpleMatrix;

public class SlopeKinematics {
    private final Translation3d[] modulePositions;
    private SimpleMatrix inverseKinematics;
    private SimpleMatrix forwardKinematics;
    
    public SlopeKinematics(Translation3d[] modulePositions){
        this.modulePositions=modulePositions;
        inverseKinematics = new SimpleMatrix(modulePositions.length * 2, 3);

        for (int i = 0; i < modulePositions.length; i++) {
            inverseKinematics.setRow(i * 2 + 0, 0, /* Start Data */ 1, 0, -modulePositions[i].getY());
            inverseKinematics.setRow(i * 2 + 1, 0, /* Start Data */ 0, 1, +modulePositions[i].getX());
        }

        forwardKinematics = inverseKinematics.pseudoInverse();

    }

    public Twist2d toTwist(SwerveModulePosition[] moduleDeltas, Angle2d imuYawOffset, Rotation3d imuBefore, Rotation3d imuAfter){
        Rotation3d imuBeforeFixed = new Rotation3d(imuYawOffset.toRotation2d()).plus(imuBefore);
        Rotation3d imuAfterFixed = new Rotation3d(imuYawOffset.toRotation2d()).plus(imuAfter);
        if (moduleDeltas.length != modulePositions.length) {
            throw new IllegalArgumentException(
                    "Number of modules is not consistent with number of module locations provided in "
                            + "constructor");
        }
        var moduleDeltaMatrix = new SimpleMatrix(modulePositions.length * 2, 1);

        for (int i = 0; i < modulePositions.length; i++) {
            var module = moduleDeltas[i];
            Translation3d steerHeading = new Translation3d(1,0,0).rotateBy(new Rotation3d(module.angle)).rotateBy(imuBeforeFixed);
            Translation3d moduleMovementThatIsNotRobotRotation = getModuleMovementThatIsNotRobotRotation(imuBeforeFixed,imuAfterFixed,steerHeading,module.distanceMeters,modulePositions[i]);
            Translation2d flattenedMovement = flattenedToPlane(moduleMovementThatIsNotRobotRotation,imuBeforeFixed);
            moduleDeltaMatrix.set(i * 2, 0, flattenedMovement.getX());
            moduleDeltaMatrix.set(i * 2 + 1, flattenedMovement.getY());
        }

        var chassisDeltaVector = forwardKinematics.mult(moduleDeltaMatrix);
        SimpleMatrix yawRotationMatrix = imuBeforeFixed.toRotation2d().unaryMinus().toMatrix().getStorage();
        chassisDeltaVector=chassisDeltaVector.mult(yawRotationMatrix);
        return new Twist2d(
                chassisDeltaVector.get(0, 0), chassisDeltaVector.get(1, 0), chassisDeltaVector.get(2, 0)+imuAfterFixed.toRotation2d().getRadians()-imuBeforeFixed.toRotation2d().getRadians());
    }
    private Translation3d moduleChange(Rotation3d difference, int moduleIndex){
        return modulePositions[moduleIndex].rotateBy(difference).minus(modulePositions[moduleIndex]);
    }
    private static Translation3d getModuleMovementThatIsNotRobotRotation(Rotation3d before, Rotation3d after, Translation3d steerHeading, double driveMovement, Translation3d modulePosition){
        Translation3d moduleTranslationFromRobotRotation = modulePosition.rotateBy(after).minus(modulePosition.rotateBy(before));
        return new Translation3d(
                PoseUtil.getSide(
                        moduleTranslationFromRobotRotation.toVector(),
                        steerHeading.toVector(),
                        driveMovement
                )
        );
    }

    private static Translation2d flattenedToPlane(Translation3d translation, Rotation3d rotationFromXYPlane){
        Vector<N3> xUnitInPlane = new Translation3d(1,0,0).rotateBy(rotationFromXYPlane).toVector();
        Vector<N3> yUnitInPlane = new Translation3d(0,1,0).rotateBy(rotationFromXYPlane).toVector();
        Vector<N3> translationVec = translation.toVector();
        return new Translation2d(
                translationVec.projection(xUnitInPlane).norm(),
                translationVec.projection(yUnitInPlane).norm()
        );
    }

}
