package frc.robot.subsystems.climber;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

public class Climber extends SubsystemBase {
    private final ClimberIOInputsAutoLogged inputs = new ClimberIOInputsAutoLogged();
    private final ClimberIO climberIO;

    private boolean runPIDControl = false;
    ProfiledPIDController pidController = new ProfiledPIDController(
            Constants.CLIMBER_kP,
            Constants.CLIMBER_kI,
            Constants.CLIMBER_kD,
            new TrapezoidProfile.Constraints( 100, Constants.CLIMBER_MAX_ACCELERATION )
    );

    ElevatorFeedforward elevatorFeedforward = new ElevatorFeedforward(
            Constants.CLIMBER_kS,
            Constants.CLIMBER_kG,
            Constants.CLIMBER_kV
    );

    public Climber( ClimberIO climberIO ) {
        this.climberIO = climberIO;
        SmartDashboard.putData( "Climber PID Controller", pidController );
    }
    @Override
    public void periodic() {
        climberIO.updateInputs( inputs );

        if( inputs.isBottomLimitSwitchActivated || inputs.isTopLimitSwitchActivated ) {
            inputs.hasBeenHomed = true;
        }

        if( inputs.hasBeenHomed && runPIDControl ){
            double voltage = MathUtil.clamp( elevatorFeedforward.calculate( pidController.getSetpoint().velocity ) + pidController.calculate( inputs.currentElevatorPosition ), -12, 12 );
            climberIO.setElevatorVoltage( voltage );
        }

        Logger.processInputs("Climber", inputs);
        Logger.recordOutput( "Climber/ElevatorGoalPosition", pidController.getGoal().position );
    }

    public void stopElevator(){
        climberIO.setElevatorSpeed( 0 );
        pidController.setGoal( inputs.currentElevatorPosition );
        pidController.reset( inputs.currentElevatorPosition );
        runPIDControl = true;
    }

    public void goToTopPosition(){
        climberIO.setElevatorSpeed( 0.55 );
        runPIDControl = false;
    }

    public void goToClimbPosition() {
        if( inputs.hasBeenHomed ) {
            if( pidController.getGoal().position != Constants.CLIMBER_CLIMB_POSITION ) {
                pidController.setGoal( Constants.CLIMBER_CLIMB_POSITION );
                pidController.reset( inputs.currentElevatorPosition );
                runPIDControl = true;
            }
        } else {
            runPIDControl = false;
            climberIO.setElevatorSpeed( -0.5 );
        }
    }

    public void goToBottomPosition(){
        climberIO.setElevatorSpeed( -0.5 );
        runPIDControl = false;
    }

    public boolean isAtTopPosition() {
        return inputs.isTopLimitSwitchActivated;
    }

    public double getCurrentPosition() {
        return inputs.currentElevatorPosition;
    }

}
