package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.climber.Climber;

public class ClimberDeploy extends Command {
    private final Climber climber;

    public ClimberDeploy( Climber climber ) {
        this.climber = climber;
    }

    @Override
    public boolean isFinished() {
        return climber.isAtTopPosition();
    }

    @Override
    public void execute() {
        climber.goToTopPosition();
    }

    @Override
    public void end( boolean interrupted ) {
        climber.stopElevator();
    }
}
