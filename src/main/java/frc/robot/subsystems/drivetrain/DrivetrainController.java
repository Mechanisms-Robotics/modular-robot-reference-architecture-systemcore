package frc.robot.subsystems.drivetrain;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.MatchState;

public class DrivetrainController {

    private final Drivetrain drivetrain;

    public DrivetrainController(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
    }

    public ChassisVelocities fieldToRobotChassisVelocities(
        ChassisVelocities fieldOriented
    ) {
        return ChassisVelocities.fromFieldRelativeSpeeds(
            fieldOriented,
            MatchState.getAlliance().isPresent() &&
            MatchState.getAlliance().get() == Alliance.RED
                ? drivetrain.getPose().getRotation().rotateBy(Rotation2d.k180deg) : drivetrain.getPose().getRotation()
        );
    }
}   
