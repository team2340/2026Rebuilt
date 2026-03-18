package frc.robot.subsystems.climber;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

public class Climber extends SubsystemBase {
    private final ClimberIOInputsAutoLogged inputs = new ClimberIOInputsAutoLogged();
    private final ClimberIO climberIO;

    private boolean latchHomed = false;
    private int latchCounter = 0;

    private boolean doLatch = false;

    public Climber( ClimberIO climberIO ) {
        this.climberIO = climberIO;
    }
    @Override
    public void periodic() {
        climberIO.updateInputs( inputs );

        if( !latchHomed ) {
            if(( inputs.latchCurrent > 0.2 || inputs.latchSpeed > -10) && latchCounter > 10) {
                latchHomed = true;
                climberIO.runLatch( 0 );
                climberIO.setLatchZero();
            } else {
                if( DriverStation.isEnabled()){
                    climberIO.runLatch( -0.02 );
                    latchCounter+= 1;
                }
            }
        } else {
            if( doLatch && inputs.latchPosition < 1.57 ) {
                climberIO.runLatch( 0.2 );
            } else {
                climberIO.runLatch( 0 );
                doLatch = false;
            }
        }

        if( inputs.isBottomLimitSwitchActivated || inputs.isTopLimitSwitchActivated ) {
            inputs.hasBeenHomed = true;
        }

        Logger.processInputs("Climber", inputs);
        Logger.recordOutput( "Climber/LatchHomed", latchHomed );
    }

    public void stopElevator(){
        climberIO.setElevatorSpeed( 0 );
    }

    public void goToTopPosition(){
        if( inputs.latchPosition < 1) {
            climberIO.setElevatorSpeed( 0.55 );
        }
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


    public void startLatch() {
        if( inputs.currentElevatorPosition < Constants.CLIMBER_CLIMB_POSITION && inputs.hasBeenHomed){
            doLatch = true;
        }
    }
    public void stopLatch(){
        climberIO.runLatch( 0 );
        doLatch = false;
    }
}
