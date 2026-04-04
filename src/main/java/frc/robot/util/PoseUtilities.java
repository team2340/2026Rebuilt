package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.Constants;
import frc.robot.subsystems.drive.Drive;
import java.util.Optional;

public class PoseUtilities {

    public static double getDistanceFromGoal( Drive drive ) {
        return drive.getPose().getTranslation().getDistance( getGoalPose( drive.getPose() ).getTranslation() );
    }

    public static Pose2d getGoalPose( Pose2d currentPose ) {
        Optional<Alliance> alliance = DriverStation.getAlliance();

        if( alliance.isPresent() ) {

            if( alliance.get() == Alliance.Red && currentPose.getX() < 12.0 ) {
                // Shoot at the red alliance zone
                return currentPose.getY() < 4 ? Constants.RED_ALLIANCE_ZONE_POSE_1 : Constants.RED_ALLIANCE_ZONE_POSE_2;
            }
            if( alliance.get() == Alliance.Blue && currentPose.getX() > 4.6 ) {
                return currentPose.getY() < 4 ? Constants.BLUE_ALLIANCE_ZONE_POSE_1 : Constants.BLUE_ALLIANCE_ZONE_POSE_2;
            }

            // Shoot at the hub
            if( alliance.get() == Alliance.Blue ) {
                return Constants.BLUE_HUB_POSE;
            } else {
                return Constants.RED_HUB_POSE;
            }

        }

        return Constants.RED_HUB_POSE;
    }

    public static TargetRelativeVelocity calculateRelativeVelocity(
            ChassisSpeeds chassisSpeeds,
            Pose2d robotPose,
            Pose2d targetPose
    ) {
        // Robot velocity (field-relative)
        double vx = chassisSpeeds.vxMetersPerSecond;
        double vy = chassisSpeeds.vyMetersPerSecond;

        // Vector from robot to target
        Translation2d toTarget = targetPose.getTranslation()
                .minus(robotPose.getTranslation());

        double distance = toTarget.getNorm();

        if (distance < 1e-6) {
            return new TargetRelativeVelocity(0.0, 0.0);
        }

        // Unit vector toward target (forward axis)
        Translation2d forward = toTarget.div(distance);

        // Perpendicular vector (right axis)
        Translation2d right = new Translation2d(
                -forward.getY(),
                forward.getX()
        );

        // Project velocity onto forward axis (approach speed)
        double vTowardTarget =
                vx * forward.getX() +
                        vy * forward.getY();

        // Project velocity onto sideways axis (crab speed)
        double vSideways =
                vx * right.getX() +
                        vy * right.getY();

        return new TargetRelativeVelocity(vTowardTarget, vSideways);
    }
}

;
