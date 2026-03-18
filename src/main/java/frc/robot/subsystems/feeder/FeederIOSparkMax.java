package frc.robot.subsystems.feeder;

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

public class FeederIOSparkMax implements FeederIO{
    SparkMax sparkMax = new SparkMax( 11, SparkLowLevel.MotorType.kBrushless );

    public FeederIOSparkMax() {
        SparkMaxConfig config = new SparkMaxConfig();
        config.idleMode( SparkBaseConfig.IdleMode.kCoast );
        config.closedLoop
                .feedbackSensor( FeedbackSensor.kPrimaryEncoder )
                .pid( Constants.FEEDER_kP,Constants.FEEDER_kI, Constants.FEEDER_kD )
                .feedForward
                .kV( Constants.FEEDER_kV )
                .kA( Constants.FEEDER_kA )
                .kS( Constants.FEEDER_kS );
        config.closedLoop.maxMotion
                .maxAcceleration( Constants.FEEDER_MAX_ACCELERATION );
        config.inverted( true );
        config.smartCurrentLimit( 40 );
        config.voltageCompensation( 12.0 );

        SparkUtil.tryUntilOk( sparkMax, 10, () -> sparkMax.configure( config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters ) );

    }

    @Override
    public void updateInputs( FeederIOInputs inputs ) {
        inputs.currentRPM = sparkMax.getEncoder().getVelocity();
    }

    @Override
    public void setFeederRPM( double rpm ) {
        sparkMax.getClosedLoopController().setSetpoint( rpm, SparkBase.ControlType.kMAXMotionVelocityControl );
    }
}
