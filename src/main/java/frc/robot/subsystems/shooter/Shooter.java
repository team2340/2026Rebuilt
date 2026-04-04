package frc.robot.subsystems.shooter;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.PoseUtilities;
import frc.robot.util.TargetRelativeVelocity;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import java.text.DecimalFormat;

public class Shooter extends SubsystemBase {
    private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();
    private final ShooterIO io;
    private final Drive drive;
    private double desiredRPM = 0;
    private boolean enabled = false;
    private static final LoggedNetworkNumber runShooterManually = new LoggedNetworkNumber( "/Tuning/ShooterManualRPM", 0 );
    private static final LoggedNetworkNumber shooterRPMTrim = new LoggedNetworkNumber( "/Tuning/ShooterRPMTrim",150 );
    private static final LoggedNetworkBoolean alwaysRunShooter = new LoggedNetworkBoolean( "/Tuning/ShooterAlwaysRun", false );
    private static final LoggedNetworkNumber kShootLeadAngleFactor = new LoggedNetworkNumber( "/Tuning/ShootOnTheMove/rpmFactor", Constants.SHOOT_ON_THE_MOVE_RPM_FACTOR );

    private double rpmOverride = 0;

    DecimalFormat df = new DecimalFormat("#.###");

    public Shooter( Drive drive, ShooterIO io) {
        this.drive = drive;
        this.io = io;
    }

    @Override
    public void periodic() {
        io.updateInputs( inputs );

        double distanceFromHub = PoseUtilities.getDistanceFromGoal( drive );

        // The amount of deviation we can be while still scoring. This angle gets higher as the robot gets closer to the hub
        Constants.HUB_ANGLE_TOLERANCE = Rotation2d.fromRadians( Math.atan( 20.85 / Units.metersToInches(distanceFromHub) ) / 2 );

        // Get the relative velocity of the robot to the hub
        TargetRelativeVelocity targetRelativeVelocity = drive.getTargetRelativeVelocity();

        double rpmAdjustment = -1 * kShootLeadAngleFactor.get() * targetRelativeVelocity.vTowardsTarget();
        if( enabled || alwaysRunShooter.get() ) {
            if( rpmOverride > 0 ){
                desiredRPM = rpmOverride;
            } else if( runShooterManually.get() > 0 ){
                // Run the shooter at whatever RPM is set in the Tuning table. This should only be used for demos or testing
                desiredRPM = runShooterManually.get();
            } else {
                // Run the shooter at the linearly interpolated value from the Constants table, and +/- whatever trim value that might be set
                desiredRPM = Constants.SHOOTER_DISTANCE_TO_RPM_TABLE.get( distanceFromHub ) + shooterRPMTrim.get() + rpmAdjustment;
            }
        } else {
            desiredRPM = 0;
        }

        Logger.recordOutput("Shooter/Distance-To-Hub", df.format( distanceFromHub ));
        Logger.recordOutput("Shooter/Desired RPM", desiredRPM );
        Logger.recordOutput("Shooter/Is at Desired RPM", isShooterAtTargetRPM() );
        Logger.recordOutput("Shooter/Angle Difference To Hub Tolerance", Constants.HUB_ANGLE_TOLERANCE.getDegrees());
        Logger.recordOutput("Shooter/Robot Approach Velocity Forward-Back", targetRelativeVelocity.vTowardsTarget() );
        Logger.recordOutput("Shooter/Robot Approach Velocity Left-Right", targetRelativeVelocity.vSideways() );
        Logger.recordOutput( "Shooter/Robot Shoot on the Move RPM Adjustment", rpmAdjustment );

        io.setShooterRPM( desiredRPM );

        Logger.processInputs("Shooter", inputs);
    }

    public void setRPMOverride(double rpm ) {
        this.rpmOverride = rpm;
    }

    public void clearRPMOverride() {
        this.rpmOverride = 0.0;
    }

    public void setShooterEnabled( boolean enabled) {
        this.enabled = enabled;
    }

    public void trimDown(int downAmount){
        shooterRPMTrim.set( shooterRPMTrim.get() - downAmount );
    }

    public void trimUp( int upAmount ){
        shooterRPMTrim.set( shooterRPMTrim.get() + upAmount );
    }

    public boolean isShooterAtTargetRPM() {
        if( desiredRPM > 0 ) {
            return Math.abs( inputs.shooterRPM - desiredRPM ) < Constants.SHOOTER_IS_AT_RPM_THRESHOLD;
        } else {
            return false;
        }
    }
}
