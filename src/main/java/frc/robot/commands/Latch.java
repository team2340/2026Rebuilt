package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.climber.Climber;

public class Latch extends Command {
    Climber climber;
    public Latch( Climber climber ){
        this.climber = climber;
    }

    @Override
    public void initialize() {
        climber.startLatch();
    }

    @Override
    public void end( boolean interrupted ) {
        climber.stopLatch();
    }
}
