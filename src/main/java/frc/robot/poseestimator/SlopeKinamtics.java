package frc.robot.poseestimator;

import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.utils.angle2d.Angle2d;

public class SlopeKinamtics {
    private final Translation3d[] modulePositions;
    public SlopeKinamtics(Translation3d[] modulePositions){
        this.modulePositions=modulePositions;
    }
    public Twist2d toTwist(SwerveModuleState[] before, SwerveModuleState[] after, Angle2d imuYawOffset, Rotation3d imuBefore, Rotation3d imuAfter){

    }
    private Translation3d moduleChange(Rotation3d difference, int moduleIndex){
        return modulePositions[moduleIndex].rotateBy(difference).minus(modulePositions[moduleIndex]);
    }
    private Translation3d getModuleMovementThatIsNotRobotRotation(Rotation3d)
}
