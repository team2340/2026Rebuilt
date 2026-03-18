package frc.robot.commands;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.drive.Drive;


public class AutoDriveToPose extends Command {
    private final Drive drive;
    private Command pathFindingCommand = null;
    private final PPHolonomicDriveController driveController = new PPHolonomicDriveController(
            new PIDConstants( 5, 0, 0 ),
            new PIDConstants( 5, 0, 0 )
    );
    private final PathPlannerTrajectoryState goalTrajectory = new PathPlannerTrajectoryState();

    private boolean isPIDMode = false;

    public AutoDriveToPose( Drive drive ) {
        this.drive = drive;
        addRequirements( drive );
    }

    @Override
    public void initialize() {
        Pose2d driveToPose = Pose2d.kZero;
        driveToPose = driveToPose.transformBy( new Transform2d( 0.5, -0, Rotation2d.k180deg ) );

        double distanceToGoal = driveToPose.getTranslation().getDistance( drive.getPose().getTranslation() );

        if( distanceToGoal < 2 ) {
            // Run using PID
            driveController.reset( drive.getPose(), drive.getChassisSpeeds() );
            goalTrajectory.pose = driveToPose;
            isPIDMode = true;
        } else {
            Pose2d approachPose = driveToPose.transformBy( new Transform2d( -1.5, -0, Rotation2d.kZero ) );
            PathPlannerPath path = new PathPlannerPath(
                    PathPlannerPath.waypointsFromPoses( drive.getPose(), approachPose, driveToPose ),
                    new PathConstraints( 5, 5, 2 * Math.PI, 3 * Math.PI ),
                    null,
                    new GoalEndState( 0, driveToPose.getRotation() )
            );
            path.preventFlipping = true;
            pathFindingCommand = AutoBuilder.followPath( path );
            CommandScheduler.getInstance().schedule( pathFindingCommand );
            isPIDMode = false;
        }
    }

    @Override
    public void execute() {
        if( isPIDMode )
        {
            ChassisSpeeds speeds = driveController.calculateRobotRelativeSpeeds( drive.getPose(), goalTrajectory );
            drive.runVelocity( speeds );
        }
    }

    @Override
    public boolean isFinished() {
        if( isPIDMode ) {
            return drive.getPose().getTranslation().getDistance( goalTrajectory.pose.getTranslation() ) < 0.02;
        } else {
            return !pathFindingCommand.isScheduled() || pathFindingCommand.isFinished();
        }
    }

    @Override
    public void end( boolean interrupted ) {
        if( pathFindingCommand != null )
            pathFindingCommand.end( interrupted );
    }
}
