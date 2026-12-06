package frc.robot.vision;

import edu.wpi.first.math.geometry.Pose3d;

public interface VisionCamera {

    Pose3d getRobotRelativeCameraPose();

    void setRobotRelativeCameraPose(Pose3d robotRelativeCameraPose);

    String getName();

    void update();

}
