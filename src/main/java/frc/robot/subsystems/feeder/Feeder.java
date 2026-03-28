package frc.robot.subsystems.feeder;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class Feeder extends SubsystemBase {
    private final FeederIOInputsAutoLogged inputs = new FeederIOInputsAutoLogged();
    private final FeederIO io;

    private boolean runFeeder = false;
    private long counter = 0;

    private final LoggedNetworkNumber feedDuration = new LoggedNetworkNumber( "/Tuning/Feeder/feedDuration", 10000 );
    private final LoggedNetworkNumber feedReverseDuration = new LoggedNetworkNumber( "/Tuning/Feeder/feedReverseDuration", 0 );

    private final LoggedNetworkNumber feedRPM = new LoggedNetworkNumber( "/Tuning/Feeder/RPM", 2500 );
    public Feeder( FeederIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        io.updateInputs( inputs );
        Logger.processInputs("Feeder", inputs);

        int desiredRPM = 0;
        if( !runFeeder ) {
            counter = 0;
        } else {
            if( counter <= feedDuration.get() ) {
                desiredRPM = (int) Math.round(feedRPM.get() );
            } else if( counter > feedDuration.get() ) {
                desiredRPM = -2500;
            }

            if( counter > feedDuration.get() + feedReverseDuration.get() ) {
                counter = 0;
            }
            counter += 1;
        }

        io.setFeederRPM( desiredRPM );

        Logger.recordOutput( "Feeder/RequestedRPM", desiredRPM );
        Logger.recordOutput( "Feeder/RunFeeder", runFeeder );

    }

    public void startFeed() {
        runFeeder = true;
    }

    public void stopFeed() {
        runFeeder = false;
    }
}
