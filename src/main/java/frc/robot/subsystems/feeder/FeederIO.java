package frc.robot.subsystems.feeder;

import org.littletonrobotics.junction.AutoLog;

public interface FeederIO {

    @AutoLog
    class FeederIOInputs {
        public double currentRPM;
    }

    default void setFeederRPM( double rpm ) {};
    default void updateInputs( FeederIOInputs inputs ) {};
}
