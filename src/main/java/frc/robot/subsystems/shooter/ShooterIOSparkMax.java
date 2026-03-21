package frc.robot.subsystems.shooter;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants;
import frc.robot.util.SparkUtil;

public class ShooterIOSparkMax implements ShooterIO{

    SparkMax sparkMax = new SparkMax( 10, SparkLowLevel.MotorType.kBrushless );
    SparkMax sparkMax2 = new SparkMax( 9, SparkLowLevel.MotorType.kBrushless );

    public ShooterIOSparkMax() {
        SparkMaxConfig config = new SparkMaxConfig();
        config.idleMode( SparkBaseConfig.IdleMode.kCoast );
        config.closedLoop
                .feedbackSensor( FeedbackSensor.kPrimaryEncoder )
                .pid( Constants.SHOOTER_kP,Constants.SHOOTER_kI, Constants.SHOOTER_kD )
                .feedForward
                .kV( Constants.SHOOTER_kV )
                .kA( Constants.SHOOTER_kA )
                .kS( Constants.SHOOTER_kS );

        config.encoder
                .uvwMeasurementPeriod(8)
                .quadratureAverageDepth(2)
                .quadratureMeasurementPeriod(8);

        config.closedLoop.maxMotion
                .maxAcceleration( Constants.SHOOTER_MAX_ACCELERATION );
        config.smartCurrentLimit( 40 );
        config.voltageCompensation( 12.0 );
        config.inverted( true );

        SparkMaxConfig followerConfig = new SparkMaxConfig();
        followerConfig.idleMode( SparkBaseConfig.IdleMode.kCoast );
        followerConfig.follow( sparkMax.getDeviceId(), true );


        SparkUtil.tryUntilOk( sparkMax, 10, () -> sparkMax.configure( config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters ) );
        SparkUtil.tryUntilOk( sparkMax2, 10, () -> sparkMax2.configure( followerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters ));

    }

    @Override
    public void updateInputs( ShooterIOInputs inputs ) {
        inputs.shooterRPM = sparkMax.getEncoder().getVelocity();
    }

    @Override
    public void setShooterRPM( double rpm ) {
        if( rpm == 0 ){
            sparkMax.set( 0 );
        } else {
            sparkMax.getClosedLoopController().setSetpoint( rpm, SparkBase.ControlType.kMAXMotionVelocityControl );
        }
    }
}
