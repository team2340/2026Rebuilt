package frc.robot.subsystems.climber;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.LimitSwitchConfig;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants;
import frc.robot.util.TunableSparkMaxClosedLoop;

public class ClimberIOSparkMax implements ClimberIO {
    private SparkMax sparkMax = new SparkMax( 12, SparkLowLevel.MotorType.kBrushless );

    SparkMaxConfig config = new SparkMaxConfig();

    public ClimberIOSparkMax(){
        config.idleMode( SparkBaseConfig.IdleMode.kBrake );

        config.inverted( false );
        config.limitSwitch.reverseLimitSwitchType( LimitSwitchConfig.Type.kNormallyClosed );
        config.limitSwitch.reverseLimitSwitchPosition( 0 );
        config.limitSwitch.reverseLimitSwitchTriggerBehavior( LimitSwitchConfig.Behavior.kStopMovingMotorAndSetPosition );

        config.limitSwitch.forwardLimitSwitchPosition( 105 );
        config.limitSwitch.forwardLimitSwitchType( LimitSwitchConfig.Type.kNormallyClosed );
        config.limitSwitch.forwardLimitSwitchTriggerBehavior( LimitSwitchConfig.Behavior.kStopMovingMotorAndSetPosition );

        sparkMax.configure( config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters );
    }

    @Override
    public void setElevatorSpeed( double speed ) {
        sparkMax.set( speed );
    }

    @Override
    public void setElevatorVoltage( double voltage ) {
        sparkMax.setVoltage( voltage );
    }

    @Override
    public void updateInputs( ClimberIOInputs inputs ) {
        inputs.currentElevatorPosition = sparkMax.getEncoder().getPosition();
        inputs.isBottomLimitSwitchActivated = sparkMax.getReverseLimitSwitch().isPressed();
        inputs.isTopLimitSwitchActivated = sparkMax.getForwardLimitSwitch().isPressed();
        inputs.currentElevatorVelocity = sparkMax.getEncoder().getVelocity();

        if( inputs.isBottomLimitSwitchActivated ) {
            sparkMax.getEncoder().setPosition( 0 );
        }
        if( inputs.isTopLimitSwitchActivated ) {
            sparkMax.getEncoder().setPosition( 105 );
        }
    }
}
