package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import static frc.robot.Constants.*;

public class Intake extends SubsystemBase {
    public enum ArmPosition {
        UP(0.580),
        SMALL_UP(0.80),
        HALF_UP(0.700),
        DOWN(0.830);

        public final double encoderPosition;
        ArmPosition(double encoderPosition){
            this.encoderPosition = encoderPosition;
        }
    }

    private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
    private final IntakeIO intake;
    private double intakePivotGoalPosition = 0;
    private final Alert encoderNotConnectedAlert = new Alert( "Pivot encoder is not connected! The arm pivot will not work!", Alert.AlertType.kError );

    ProfiledPIDController pivotPIDController = new ProfiledPIDController(
            PIVOT_kP,PIVOT_kI,PIVOT_kD, new TrapezoidProfile.Constraints( PIVOT_MAX_SPEED, PIVOT_MAX_ACCEL )
    );
    ArmFeedforward armFeedforward = new ArmFeedforward( PIVOT_kS, PIVOT_kG, PIVOT_kV );

    LoggedNetworkNumber tuningPivotSpeed = new LoggedNetworkNumber( "/Tuning/Pivot/MaxSpeed", PIVOT_MAX_SPEED );
    LoggedNetworkNumber tuningPivotAccel = new LoggedNetworkNumber( "/Tuning/Pivot/MaxAccel", PIVOT_MAX_ACCEL );
    LoggedNetworkNumber tuningPivotkS = new LoggedNetworkNumber( "/Tuning/Pivot/kS", PIVOT_kS );
    LoggedNetworkNumber tuningPivotkG = new LoggedNetworkNumber( "/Tuning/Pivot/kG", PIVOT_kG );
    LoggedNetworkNumber tuningPivotkV = new LoggedNetworkNumber( "/Tuning/Pivot/kV", PIVOT_kV );
    LoggedNetworkNumber tuningPivotkP = new LoggedNetworkNumber( "/Tuning/Pivot/kP", PIVOT_kP );
    LoggedNetworkNumber tuningPivotkI = new LoggedNetworkNumber( "/Tuning/Pivot/kI", PIVOT_kI );
    LoggedNetworkNumber tuningPivotkD = new LoggedNetworkNumber( "/Tuning/Pivot/kD", PIVOT_kD );

    public Intake( IntakeIO intake ) {
        this.intake = intake;
    }

    @Override
    public void periodic() {
        intake.updateIO( inputs );
        inputs.pivotGoalPosition = intakePivotGoalPosition;

        if( pivotPIDController.atSetpoint() && inputs.pivotGoalPosition != 0) {
            //inputs.pivotGoalPosition = 0;
        }
        
        if(
            tuningPivotSpeed.get() != pivotPIDController.getConstraints().maxVelocity ||
            tuningPivotAccel.get() != pivotPIDController.getConstraints().maxAcceleration ||
            tuningPivotkS.get() != armFeedforward.getKs() ||
            tuningPivotkG.get() != armFeedforward.getKg() ||
            tuningPivotkV.get() != armFeedforward.getKv() ||
            tuningPivotkP.get() != pivotPIDController.getP() ||
            tuningPivotkI.get() != pivotPIDController.getI() ||
            tuningPivotkD.get() != pivotPIDController.getD()
        ) {
            // Set new values
            pivotPIDController.setConstraints( new TrapezoidProfile.Constraints( tuningPivotSpeed.get(), tuningPivotAccel.get() ) );
            pivotPIDController.setP( tuningPivotkP.get() );
            pivotPIDController.setI( tuningPivotkI.get() );
            pivotPIDController.setD( tuningPivotkD.get() );

            armFeedforward.setKv( tuningPivotkV.get() );
            armFeedforward.setKs( tuningPivotkS.get() );
            armFeedforward.setKg( tuningPivotkG.get() );

            pivotPIDController.reset( inputs.pivotPosition );
            pivotPIDController.setGoal( intakePivotGoalPosition );
            System.out.println("Loading new PIDF Settings for Pivot");
        }

        encoderNotConnectedAlert.set( !inputs.pivotEncoderConnected );


        if( intakePivotGoalPosition != 0 && inputs.pivotEncoderConnected ) {
            double pidControllerValue = MathUtil.clamp( pivotPIDController.calculate( inputs.pivotPosition ), -12, 12 );
            intake.runPivotVoltage( pidControllerValue + armFeedforward.calculate( inputs.pivotPosition, inputs.pivotVelocity ) );
        } else {
            intake.runPivotVoltage( 0 );
        }

        Logger.processInputs("Intake", inputs);
    }

    public void runIntakeReverse() {
        intake.runIntakeReverse();
    }
    public void runIntake() {
        intake.runIntake();
    }

    public void stopIntake() {
        intake.stopIntake();
    }

    public void setPivotSpeed(double speed){
        tuningPivotSpeed.set( speed );
    }
    public void setIntakePosition( double position ) {
        if( position < ArmPosition.UP.encoderPosition && position != 0) {
            position = ArmPosition.UP.encoderPosition;
        }

        intakePivotGoalPosition = position;
        pivotPIDController.reset( inputs.pivotPosition );
        pivotPIDController.setGoal( intakePivotGoalPosition );
    }

    public void setIntakePosition( ArmPosition position ) {
        setIntakePosition( position.encoderPosition );
    }

    public ArmPosition getIntakePosition() {
        for( ArmPosition position : ArmPosition.values() )
        {
            if( Math.abs(inputs.pivotPosition - position.encoderPosition) < 0.02 ) {
                return position;
            }
        }

        return null;
    }

}
