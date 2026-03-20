package frc.robot.subsystems.intake;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj.smartdashboard.*;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.util.FlywheelVisualizer;

public class IntakeIOSim implements IntakeIO {
    DCMotor motorSim = DCMotor.getNEO( 1 );
    private double rpm = 0;
    SingleJointedArmSim armSim = new SingleJointedArmSim(
            motorSim,
            100,
            0.01,
            Units.inchesToMeters(12),
            Units.degreesToRadians( 0 ),
            Units.degreesToRadians( 90 ),
            false,
            Units.degreesToRadians( -90 ) );


    SparkMax pivotSparkMax = new SparkMax(14, SparkLowLevel.MotorType.kBrushless);
    SparkMaxSim pivotSparkMaxSim = new SparkMaxSim( pivotSparkMax, motorSim );

    FlywheelVisualizer intakeVisualizer = new FlywheelVisualizer( "Intake" );

    private final Mechanism2d intakePivotMech = new Mechanism2d( 3, 3 );
    MechanismRoot2d intakePivotRoot = intakePivotMech.getRoot( "IntakePivot", 0.5, 0.5 );
    MechanismLigament2d intakePivot = intakePivotRoot.append( new MechanismLigament2d( "arm", 2, -90, 3, new Color8Bit( Color.kPurple) ) );

    public IntakeIOSim() {
        SmartDashboard.putData( "IntakePivot", intakePivotMech );
    }
    @Override
    public void updateIO( IntakeIOInputs inputs ) {
        inputs.currentRPM = rpm;
        intakeVisualizer.setRPM( rpm );

        inputs.pivotEncoderConnected = true;

        armSim.setInput(  pivotSparkMaxSim.getAppliedOutput() * RoboRioSim.getVInVoltage() );
        armSim.update( 0.02 );

        pivotSparkMaxSim.iterate( Units.radiansPerSecondToRotationsPerMinute( armSim.getVelocityRadPerSec() ), RoboRioSim.getVInVoltage(),0.02 );
        RoboRioSim.setVInVoltage( BatterySim.calculateDefaultBatteryLoadedVoltage( armSim.getCurrentDrawAmps() ) );

        inputs.pivotPosition = armSim.getAngleRads();


        double encoderValue = inputs.pivotPosition; // 0.580 to 0.830
        double minEnc = Intake.ArmPosition.DOWN.encoderPosition;
        double maxEnc = Intake.ArmPosition.UP.encoderPosition;
        double angle = (encoderValue - minEnc) / (maxEnc - minEnc) * 90;

        intakePivot.setAngle( angle );
    }

    @Override
    public void runIntake() {
        rpm = 1000;
    }

    @Override
    public void stopIntake() {
        rpm = 0;
    }

    @Override
    public void runIntakeReverse() {
        rpm = -1000;
    }

    @Override
    public void runPivotVoltage( double voltage ) {
        pivotSparkMax.setVoltage( voltage );
    }
}
