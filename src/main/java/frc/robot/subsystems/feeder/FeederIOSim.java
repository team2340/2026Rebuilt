package frc.robot.subsystems.feeder;

public class FeederIOSim implements FeederIO{

    private double rpm;

    @Override
    public void setFeederRPM( double rpm ) {
        this.rpm = rpm;
    }

    @Override
    public void updateInputs( FeederIOInputs inputs ) {
        inputs.currentRPM = rpm;
    }
}
