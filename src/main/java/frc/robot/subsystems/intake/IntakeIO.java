package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {

    @AutoLog
    class IntakeIOInputs {
        public double currentRPM;
        public double pivotPosition;
        public double pivotVelocity;
        public boolean pivotEncoderConnected;
        public double pivotGoalPosition;
    }

    default void updateIO( IntakeIOInputs inputs ) {}
    default void runIntake() {}
    default void stopIntake() {}
    default void runIntakeReverse() {}
    default void runPivotVoltage( double voltage) {}


}
