package frc.robot.util.shooter;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Where the robot is and how it is moving, as the shot solver needs it. {@code Drive} implements
 * this, and every shooting command takes a {@code RobotMotion} instead of separate pose and speed
 * suppliers, so a binding cannot hand the solver speeds in the wrong frame.
 */
public interface RobotMotion {
    /** Field-relative robot pose. */
    Pose2d getPose();

    /** Measured chassis speeds in the ROBOT frame (vx = robot forward). */
    ChassisSpeeds getChassisSpeeds();
}
