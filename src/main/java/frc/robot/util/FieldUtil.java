package frc.robot.util;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;

import frc.robot.CONSTANTS.FieldConstants;

public class FieldUtil {
    public static Alliance getAlliance() {
        if (MatchState.getAlliance().isPresent()) {
            return MatchState.getAlliance().get();
        }
        
        return Alliance.RED;
    }

    public static Pose2d flipPose(Pose2d pose) {
        return new Pose2d(pose.getX(), FieldConstants.WIDTH - pose.getY(), pose.getRotation().unaryMinus());
    }
}
