package frc.robot.subsystems.climber;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

public class Climber extends SubsystemBase {
    private final ClimberIOInputsAutoLogged inputs = new ClimberIOInputsAutoLogged();
    private final ClimberIO climberIO;

    public Climber( ClimberIO climberIO ) {
        this.climberIO = climberIO;
    }
    @Override
    public void periodic() {
        climberIO.updateInputs( inputs );

        if( inputs.isBottomLimitSwitchActivated || inputs.isTopLimitSwitchActivated ) {
            inputs.hasBeenHomed = true;
        }

        Logger.processInputs("Climber", inputs);
    }

    public void stopElevator(){
        climberIO.setElevatorSpeed( 0 );
    }

    public void goToTopPosition(){
        climberIO.setElevatorSpeed( 0.55 );
    }

    public void goToBottomPosition(){
        climberIO.setElevatorSpeed( -0.5 );
    }

    public boolean isAtTopPosition() {
        return inputs.isTopLimitSwitchActivated;
    }

    public double getCurrentPosition() {
        return inputs.currentElevatorPosition;
    }

}
