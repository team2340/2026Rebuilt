package frc.robot.subsystems.intake;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import frc.robot.util.SparkUtil;

public class IntakeIOSparkMax implements IntakeIO{
    SparkMax intakeSparkMax = new SparkMax( 15, SparkLowLevel.MotorType.kBrushless );
    SparkMax pivotSparkMax = new SparkMax( 14, SparkLowLevel.MotorType.kBrushless );

    private DutyCycleEncoder pivotEncoder = new DutyCycleEncoder(1);
    SparkMaxConfig pivotConfig = new SparkMaxConfig();
    boolean hasFoundPivotPosition = false;


    public IntakeIOSparkMax() {

        pivotConfig.smartCurrentLimit( 30 );
        pivotConfig.idleMode( SparkBaseConfig.IdleMode.kBrake );
        pivotConfig.inverted( true );

        SparkUtil.tryUntilOk( pivotSparkMax, 10, () -> pivotSparkMax.configure( pivotConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters ) );

    }


    @Override
    public void updateIO( IntakeIOInputs inputs ) {

        // If the pivot encoder is at the bottom or the top, then set the spark max's relative encoder to the correct position, and then
        // enable soft limits
        if( !hasFoundPivotPosition && Math.abs( pivotEncoder.get() - Intake.ArmPosition.DOWN.encoderPosition ) < .015 ) {
            hasFoundPivotPosition = true;
            setSoftLimits();
            pivotSparkMax.getEncoder().setPosition( 90 );
        } else if( !hasFoundPivotPosition && Math.abs( pivotEncoder.get() - Intake.ArmPosition.UP.encoderPosition ) < .015){
            hasFoundPivotPosition = true;
            setSoftLimits();
            pivotSparkMax.getEncoder().setPosition( 0 );
        }

        inputs.currentRPM = intakeSparkMax.getEncoder().getVelocity();
        inputs.pivotPosition = pivotEncoder.get();
        inputs.pivotVelocity = pivotSparkMax.getEncoder().getVelocity();
        inputs.pivotEncoderConnected = pivotEncoder.isConnected();
    }

    private void setSoftLimits() {
        pivotConfig.softLimit.forwardSoftLimit( 100 );
        pivotConfig.softLimit.forwardSoftLimitEnabled( true );
        pivotConfig.softLimit.reverseSoftLimit( -10 );
        pivotConfig.softLimit.reverseSoftLimitEnabled( true );
        SparkUtil.tryUntilOk( pivotSparkMax, 10, () -> pivotSparkMax.configure( pivotConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters ) );
    }

    @Override
    public void runIntake() {
        intakeSparkMax.set( 1 );
    }

    @Override
    public void stopIntake() {
        intakeSparkMax.set( 0.0 );
    }

    @Override
    public void runIntakeReverse() {
        intakeSparkMax.set( -1 );
    }

    @Override
    public void runPivotVoltage( double voltage ) {
        pivotSparkMax.setVoltage( voltage );
    }
}
