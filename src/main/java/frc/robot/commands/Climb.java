package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.climber.Climber;

public class Climb extends Command {
    private final Climber climber;

    public Climb( Climber climber ) {
        this.climber = climber;
    }

    @Override
    public boolean isFinished() {
        return climber.getCurrentPosition() < Constants.CLIMBER_CLIMB_POSITION;
    }

    @Override
    public void execute() {
        climber.goToBottomPosition();
    }

    @Override
    public void end( boolean interrupted ) {
        climber.stopElevator();
    }
}
