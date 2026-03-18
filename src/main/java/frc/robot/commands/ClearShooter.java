package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.shooter.Shooter;

public class ClearShooter extends Command {
    private final Shooter shooter;
    private final Feeder feeder;
    private final Intake intake;

    public ClearShooter( Shooter shooter, Feeder feeder, Intake intake ){
        this.shooter = shooter;
        this.feeder = feeder;
        this.intake = intake;
    }


    @Override
    public void execute() {
        feeder.startFeed();
    }

    @Override
    public void initialize() {
        shooter.setRPMOverride(500);
        shooter.setShooterEnabled( true );
        intake.setPivotSpeed( Constants.PIVOT_CLEAR_SPEED );
        intake.setIntakePosition( Intake.ArmPosition.UP );
        intake.runIntake();
    }

    @Override
    public boolean isFinished() {
        return intake.getIntakePosition() == Intake.ArmPosition.UP;
    }

    @Override
    public void end( boolean interrupted ) {
        shooter.setShooterEnabled( false );
        feeder.stopFeed();
        intake.stopIntake();
        intake.setPivotSpeed( Constants.PIVOT_MAX_SPEED );
        intake.setIntakePosition( 0 );
    }
}
