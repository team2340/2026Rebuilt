package frc.robot.subsystems.intake;

public class IntakeIOSim implements IntakeIO {
    private double rpm = 0;

    @Override
    public void updateIO( IntakeIOInputs inputs ) {
        inputs.currentRPM = rpm;
        inputs.pivotEncoderConnected = true;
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

    }
}
