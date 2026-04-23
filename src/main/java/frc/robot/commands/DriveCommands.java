// Copyright (c) 2021-2025 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.util.PoseUtilities;
import frc.robot.util.TargetRelativeVelocity;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.LinkedList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class DriveCommands {
    private static final double SLOW_SPEED_MULTIPLIER = 0.50;
    private static final double DEADBAND = 0.1;
    private static final double ANGLE_KP = 3.5;
    private static final double ANGLE_KD = 0.01;
    private static final double ANGLE_MAX_VELOCITY = 10;
    private static final double ANGLE_MAX_ACCELERATION = 80;
    private static final double FF_START_DELAY = 2.0; // Secs
    private static final double FF_RAMP_RATE = 0.1; // Volts/Sec
    private static final double WHEEL_RADIUS_MAX_VELOCITY = 0.25; // Rad/Sec
    private static final double WHEEL_RADIUS_RAMP_RATE = 0.05; // Rad/Sec^2

    private static final LoggedNetworkBoolean slowModeOverride = new LoggedNetworkBoolean( "/Tuning/SlowDrive", false );
    private static final LoggedNetworkBoolean isRobotCentricMode = new LoggedNetworkBoolean( "/Tuning/RobotCentricMode", false );
    private static final LoggedNetworkNumber kShootLeadAngleFactor = new LoggedNetworkNumber( "/Tuning/ShootOnTheMove/strafeFactor", Constants.SHOOT_ON_THE_MOVE_LEAD_ANGLE_FACTOR );

    // Create PID controller
    private final static ProfiledPIDController angleController =
            new ProfiledPIDController(
                    ANGLE_KP,
                    0.0,
                    ANGLE_KD,
                    new TrapezoidProfile.Constraints( ANGLE_MAX_VELOCITY, ANGLE_MAX_ACCELERATION ) );

    private DriveCommands() {
        angleController.enableContinuousInput( -Math.PI, Math.PI );
    }

    private static Translation2d getLinearVelocityFromJoysticks( double x, double y ) {
        // Apply deadband
        double linearMagnitude = MathUtil.applyDeadband( Math.hypot( x, y ), DEADBAND );
        Rotation2d linearDirection = new Rotation2d( Math.atan2( y, x ) );

        // Square magnitude for more precise control
        linearMagnitude = linearMagnitude * linearMagnitude;

        // Return new linear velocity
        return new Pose2d( Translation2d.kZero, linearDirection )
                .transformBy( new Transform2d( linearMagnitude, 0.0, Rotation2d.kZero ) )
                .getTranslation();
    }

    public static Command rotateToHubCommand(Drive drive){
        Command cmd = joystickDrive( drive,
                () -> 0.0,
                () -> 0.0,
                () -> 0.0,
                () -> true,
                () -> true,
                () -> true);
        cmd.addRequirements( drive );

        return cmd;
    }

    /**
     * Field relative drive command using two joysticks (controlling linear and angular velocities).
     */
    public static Command joystickDrive(
            Drive drive,
            DoubleSupplier xSupplier,
            DoubleSupplier ySupplier,
            DoubleSupplier omegaSupplier,
            BooleanSupplier rotateToTag,
            BooleanSupplier goFastSupplier,
            BooleanSupplier goSlowSupplier) {
        return Commands.run(
                () -> {
                    // Get linear velocity
                    Translation2d linearVelocity =
                            getLinearVelocityFromJoysticks( xSupplier.getAsDouble(), ySupplier.getAsDouble() );

                    double omega = 0;

                    Pose2d relativePose = drive.getPose().relativeTo( PoseUtilities.getGoalPose( drive.getPose() ) );

                    double angleRelative = drive.getPose().getRotation().getRadians() - Constants.AUTO_ROTATE_ANGLE_OFFSET -
                            Math.atan( relativePose.getY() / relativePose.getX() ) -
                            PoseUtilities.getGoalPose( drive.getPose() ).getRotation().getRadians();
                    angleRelative = MathUtil.angleModulus( angleRelative );


                    drive.setAngleRelativeToHubRadians( angleRelative );
                    Logger.recordOutput( "Drive/Angle Difference To Hub", angleRelative);
                    Logger.recordOutput( "Drive/Is Robot Facing Hub", drive.isRobotFacingHub() );
                    Logger.recordOutput( "Drive/AutoAimGoalPose", PoseUtilities.getGoalPose( drive.getPose() ) );

                    TargetRelativeVelocity targetRelativeVelocity = drive.getTargetRelativeVelocity();
                    angleRelative += targetRelativeVelocity.vSideways() * kShootLeadAngleFactor.get();

                    if( rotateToTag.getAsBoolean() && drive.shouldRotateToHub() ) {
                        omega = angleController.calculate(
                                angleRelative,
                                0 );

                    } else {
                        // Joystick control
                        // Apply rotation deadband
                        omega = MathUtil.applyDeadband( omegaSupplier.getAsDouble(), DEADBAND );
                        // Square rotation value for more precise control
                        omega = Math.copySign( omega * omega, omega ) * drive.getMaxAngularSpeedRadPerSec();
                        omega = omega * .25;
                    }

                    // Convert to field relative speeds & send command
                    double multiplier = SLOW_SPEED_MULTIPLIER;;
                    if( goFastSupplier.getAsBoolean() == true ) {
                        multiplier = 1.0;
                    }
                    if( goSlowSupplier.getAsBoolean() == true || slowModeOverride.getAsBoolean() == true ) {
                        multiplier = 0.25;
                    }
                    if( rotateToTag.getAsBoolean() == true ) {
                        //multiplier = 0.15;
                    }
                    ChassisSpeeds speeds =
                            new ChassisSpeeds(
                                    linearVelocity.getX() * drive.getMaxLinearSpeedMetersPerSec() * multiplier,
                                    linearVelocity.getY() * drive.getMaxLinearSpeedMetersPerSec() * multiplier,
                                    omega );
                    boolean isFlipped =
                            DriverStation.getAlliance().isPresent()
                                    && DriverStation.getAlliance().get() == Alliance.Red;

                    if( isRobotCentricMode.get() ) {
                        drive.runVelocitySetpointGenerator( speeds );
                    } else {
                        drive.runVelocitySetpointGenerator(
                                ChassisSpeeds.fromFieldRelativeSpeeds(
                                        speeds,
                                        isFlipped
                                                ? drive.getRotation().plus( new Rotation2d( Math.PI ) )
                                                : drive.getRotation() ) );


                    }
                },
                drive );
    }

    /**
     * Field relative drive command using joystick for linear control and PID for angular control.
     * Possible use cases include snapping to an angle, aiming at a vision target, or controlling
     * absolute rotation with a joystick.
     */
    public static Command joystickDriveAtAngle(
            Drive drive,
            DoubleSupplier xSupplier,
            DoubleSupplier ySupplier,
            Supplier<Rotation2d> rotationSupplier,
            BooleanSupplier goFastSupplier) {

        // Create PID controller
        ProfiledPIDController angleController =
                new ProfiledPIDController(
                        ANGLE_KP,
                        0.0,
                        ANGLE_KD,
                        new TrapezoidProfile.Constraints( ANGLE_MAX_VELOCITY, ANGLE_MAX_ACCELERATION ) );
        angleController.enableContinuousInput( -Math.PI, Math.PI );

        // Construct command
        return Commands.run(
                        () -> {
                            // Get linear velocity
                            Translation2d linearVelocity =
                                    getLinearVelocityFromJoysticks( xSupplier.getAsDouble(), ySupplier.getAsDouble() );

                            // Calculate angular speed
                            double omega =
                                    angleController.calculate(
                                            drive.getRotation().getRadians(), rotationSupplier.get().getRadians() );

                            // Convert to field relative speeds & send command
                            ChassisSpeeds speeds =
                                    new ChassisSpeeds(
                                            linearVelocity.getX() * drive.getMaxLinearSpeedMetersPerSec() * (goFastSupplier.getAsBoolean() ? 1.0 : SLOW_SPEED_MULTIPLIER),
                                            linearVelocity.getY() * drive.getMaxLinearSpeedMetersPerSec() * (goFastSupplier.getAsBoolean() ? 1.0 : SLOW_SPEED_MULTIPLIER),
                                            omega );
                            boolean isFlipped =
                                    DriverStation.getAlliance().isPresent()
                                            && DriverStation.getAlliance().get() == Alliance.Red;
                            if( isRobotCentricMode.get() ) {
                                drive.runVelocity( speeds );
                            } else {
                                drive.runVelocity(
                                        ChassisSpeeds.fromFieldRelativeSpeeds(
                                                speeds,
                                                isFlipped
                                                        ? drive.getRotation().plus( new Rotation2d( Math.PI ) )
                                                        : drive.getRotation() ) );
                            }
                        },
                        drive )

                // Reset PID controller when command starts
                .beforeStarting( () -> angleController.reset( drive.getRotation().getRadians() ) );
    }

    /**
     * Measures the velocity feedforward constants for the drive motors.
     *
     * <p>This command should only be used in voltage control mode.
     */
    public static Command feedforwardCharacterization( Drive drive ) {
        List<Double> velocitySamples = new LinkedList<>();
        List<Double> voltageSamples = new LinkedList<>();
        Timer timer = new Timer();

        return Commands.sequence(
                // Reset data
                Commands.runOnce(
                        () -> {
                            velocitySamples.clear();
                            voltageSamples.clear();
                        } ),

                // Allow modules to orient
                Commands.run(
                                () -> {
                                    drive.runCharacterization( 0.0 );
                                },
                                drive )
                        .withTimeout( FF_START_DELAY ),

                // Start timer
                Commands.runOnce( timer::restart ),

                // Accelerate and gather data
                Commands.run(
                                () -> {
                                    double voltage = timer.get() * FF_RAMP_RATE;
                                    drive.runCharacterization( voltage );
                                    velocitySamples.add( drive.getFFCharacterizationVelocity() );
                                    voltageSamples.add( voltage );
                                },
                                drive )

                        // When cancelled, calculate and print results
                        .finallyDo(
                                () -> {
                                    int n = velocitySamples.size();
                                    double sumX = 0.0;
                                    double sumY = 0.0;
                                    double sumXY = 0.0;
                                    double sumX2 = 0.0;
                                    for( int i = 0; i < n; i++ ) {
                                        sumX += velocitySamples.get( i );
                                        sumY += voltageSamples.get( i );
                                        sumXY += velocitySamples.get( i ) * voltageSamples.get( i );
                                        sumX2 += velocitySamples.get( i ) * velocitySamples.get( i );
                                    }
                                    double kS = ( sumY * sumX2 - sumX * sumXY ) / ( n * sumX2 - sumX * sumX );
                                    double kV = ( n * sumXY - sumX * sumY ) / ( n * sumX2 - sumX * sumX );

                                    NumberFormat formatter = new DecimalFormat( "#0.00000" );
                                    System.out.println( "********** Drive FF Characterization Results **********" );
                                    System.out.println( "\tkS: " + formatter.format( kS ) );
                                    System.out.println( "\tkV: " + formatter.format( kV ) );
                                } ) );
    }

    /**
     * Measures the robot's wheel radius by spinning in a circle.
     */
    public static Command wheelRadiusCharacterization( Drive drive ) {
        SlewRateLimiter limiter = new SlewRateLimiter( WHEEL_RADIUS_RAMP_RATE );
        WheelRadiusCharacterizationState state = new WheelRadiusCharacterizationState();

        return Commands.parallel(
                // Drive control sequence
                Commands.sequence(
                        // Reset acceleration limiter
                        Commands.runOnce(
                                () -> {
                                    limiter.reset( 0.0 );
                                } ),

                        // Turn in place, accelerating up to full speed
                        Commands.run(
                                () -> {
                                    double speed = limiter.calculate( WHEEL_RADIUS_MAX_VELOCITY );
                                    drive.runVelocity( new ChassisSpeeds( 0.0, 0.0, speed ) );
                                },
                                drive ) ),

                // Measurement sequence
                Commands.sequence(
                        // Wait for modules to fully orient before starting measurement
                        Commands.waitSeconds( 1.0 ),

                        // Record starting measurement
                        Commands.runOnce(
                                () -> {
                                    state.positions = drive.getWheelRadiusCharacterizationPositions();
                                    state.lastAngle = drive.getRotation();
                                    state.gyroDelta = 0.0;
                                } ),

                        // Update gyro delta
                        Commands.run(
                                        () -> {
                                            var rotation = drive.getRotation();
                                            state.gyroDelta += Math.abs( rotation.minus( state.lastAngle ).getRadians() );
                                            state.lastAngle = rotation;
                                        } )

                                // When cancelled, calculate and print results
                                .finallyDo(
                                        () -> {
                                            double[] positions = drive.getWheelRadiusCharacterizationPositions();
                                            double wheelDelta = 0.0;
                                            for( int i = 0; i < 4; i++ ) {
                                                wheelDelta += Math.abs( positions[i] - state.positions[i] ) / 4.0;
                                            }
                                            double wheelRadius =
                                                    ( state.gyroDelta * DriveConstants.driveBaseRadius ) / wheelDelta;

                                            NumberFormat formatter = new DecimalFormat( "#0.000" );
                                            System.out.println(
                                                    "********** Wheel Radius Characterization Results **********" );
                                            System.out.println(
                                                    "\tWheel Delta: " + formatter.format( wheelDelta ) + " radians" );
                                            System.out.println(
                                                    "\tGyro Delta: " + formatter.format( state.gyroDelta ) + " radians" );
                                            System.out.println(
                                                    "\tWheel Radius: "
                                                            + formatter.format( wheelRadius )
                                                            + " meters, "
                                                            + formatter.format( Units.metersToInches( wheelRadius ) )
                                                            + " inches" );
                                        } ) ) );
    }

    private static class WheelRadiusCharacterizationState {
        double[] positions = new double[4];
        Rotation2d lastAngle = Rotation2d.kZero;
        double gyroDelta = 0.0;
    }
}
