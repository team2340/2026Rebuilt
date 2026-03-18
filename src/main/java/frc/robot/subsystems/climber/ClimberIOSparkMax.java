package frc.robot.subsystems.climber;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.LimitSwitchConfig;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

public class ClimberIOSparkMax implements ClimberIO {
    private SparkMax sparkMax = new SparkMax( 12, SparkLowLevel.MotorType.kBrushless );
    private SparkMax latchSparkMax = new SparkMax( 13, SparkLowLevel.MotorType.kBrushless );
    public ClimberIOSparkMax(){
        SparkMaxConfig config = new SparkMaxConfig();
        config.idleMode( SparkBaseConfig.IdleMode.kBrake );

        config.inverted( false );
        config.limitSwitch.reverseLimitSwitchType( LimitSwitchConfig.Type.kNormallyClosed );
        config.limitSwitch.reverseLimitSwitchPosition( 0 );
        config.limitSwitch.reverseLimitSwitchTriggerBehavior( LimitSwitchConfig.Behavior.kStopMovingMotorAndSetPosition );

        config.limitSwitch.forwardLimitSwitchPosition( 105 );
        config.limitSwitch.forwardLimitSwitchType( LimitSwitchConfig.Type.kNormallyClosed );
        config.limitSwitch.forwardLimitSwitchTriggerBehavior( LimitSwitchConfig.Behavior.kStopMovingMotorAndSetPosition );

        sparkMax.configure( config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters );

        SparkMaxConfig latchConfig = new SparkMaxConfig();
        latchConfig.smartCurrentLimit( 20 );
        latchConfig.idleMode( SparkBaseConfig.IdleMode.kBrake );
        latchSparkMax.configure( latchConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters );
    }

    @Override
    public void setLatchZero() {
        latchSparkMax.getEncoder().setPosition( 0 );
    }

    @Override
    public void setElevatorSpeed( double speed ) {
        sparkMax.set( speed );
    }

    @Override
    public void runLatch( double speed ) {
        latchSparkMax.set( speed );
    }

    @Override
    public void updateInputs( ClimberIOInputs inputs ) {
        inputs.currentElevatorPosition = sparkMax.getEncoder().getPosition();
        inputs.isBottomLimitSwitchActivated = sparkMax.getReverseLimitSwitch().isPressed();
        inputs.isTopLimitSwitchActivated = sparkMax.getForwardLimitSwitch().isPressed();

        if( inputs.isBottomLimitSwitchActivated ) {
            sparkMax.getEncoder().setPosition( 0 );
        }
        if( inputs.isTopLimitSwitchActivated ) {
            sparkMax.getEncoder().setPosition( 105 );
        }

        inputs.latchCurrent = latchSparkMax.getOutputCurrent();
        inputs.latchSpeed = latchSparkMax.getEncoder().getVelocity();
        inputs.latchPosition = latchSparkMax.getEncoder().getPosition();
    }
}
