package frc.robot.subsystems.climber;

import org.littletonrobotics.junction.AutoLog;

public interface ClimberIO {

    @AutoLog
    public class ClimberIOInputs{
        double currentElevatorPosition = 0;
        boolean hasBeenHomed = false;
        boolean isTopLimitSwitchActivated = false;
        boolean isBottomLimitSwitchActivated = false;
        double latchSpeed = 0;
        double latchCurrent = 0;
        double latchPosition = 0;
    }

    default void updateInputs( ClimberIOInputs inputs ){}
    default void setElevatorSpeed(double speed){}
    default void runLatch(double speed){}
    default void setLatchZero(){}
}
