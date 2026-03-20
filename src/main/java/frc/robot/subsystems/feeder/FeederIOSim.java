package frc.robot.subsystems.feeder;

import frc.robot.util.FlywheelVisualizer;

public class FeederIOSim implements FeederIO{

    private double rpm;

    private FlywheelVisualizer visualizer = new FlywheelVisualizer( "Feeder" );

    @Override
    public void setFeederRPM( double rpm ) {
        this.rpm = rpm;
    }

    @Override
    public void updateInputs( FeederIOInputs inputs ) {
        inputs.currentRPM = rpm;

        visualizer.setRPM( rpm );
    }
}
