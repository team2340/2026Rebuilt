package frc.robot.subsystems.intake;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import frc.robot.util.SparkUtil;

public class IntakeIOSparkMax implements IntakeIO{
    SparkMax intakeSparkMax = new SparkMax( 15, SparkLowLevel.MotorType.kBrushless );
    SparkMax pivotSparkMax = new SparkMax( 14, SparkLowLevel.MotorType.kBrushless );
    private DutyCycleEncoder pivotEncoder = new DutyCycleEncoder(0);

    public IntakeIOSparkMax() {

        SparkMaxConfig config = new SparkMaxConfig();
        config.smartCurrentLimit( 30 );
        config.idleMode( SparkBaseConfig.IdleMode.kBrake );
        config.inverted( true );

        SparkUtil.tryUntilOk( pivotSparkMax, 10, () -> pivotSparkMax.configure( config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters ) );

    }


    @Override
    public void updateIO( IntakeIOInputs inputs ) {
        inputs.currentRPM = intakeSparkMax.getEncoder().getVelocity();
        inputs.pivotPosition = pivotEncoder.get();
        inputs.pivotVelocity = pivotSparkMax.getEncoder().getVelocity();
        inputs.pivotEncoderConnected = pivotEncoder.isConnected();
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
