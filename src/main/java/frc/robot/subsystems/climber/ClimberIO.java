package frc.robot.subsystems.climber;

import org.littletonrobotics.junction.AutoLog;

public interface ClimberIO {

    @AutoLog
    public class ClimberIOInputs{
        double currentElevatorPosition = 0;
        double currentElevatorVelocity = 0;
        boolean hasBeenHomed = false;
        boolean isTopLimitSwitchActivated = false;
        boolean isBottomLimitSwitchActivated = false;

    }

    default void updateInputs( ClimberIOInputs inputs ){}
    default void setElevatorSpeed(double speed){}
    default void setElevatorVoltage(double voltage){}
}
