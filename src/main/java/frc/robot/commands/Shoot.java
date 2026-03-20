package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.LEDS;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.Intake.ArmPosition;
import frc.robot.subsystems.shooter.Shooter;

public class Shoot extends Command {
    private final Shooter shooter;
    private final Drive drive;
    private final Feeder feeder;
    private final Intake intake;
    private Intake.ArmPosition desiredArm = ArmPosition.HALF_UP;
    double timeout = 0;
    double timeoutThreshold = 100;
    int iteration = 0;

    public Shoot( Shooter shooter, Drive drive, Feeder feeder, Intake intake ){
        this.shooter = shooter;
        this.drive = drive;
        this.feeder = feeder;
        this.intake = intake;
    }


    @Override
    public void execute() {
        timeout += 1;
        if( (  desiredArm == ArmPosition.HALF_UP) && timeout >= timeoutThreshold ) {
            desiredArm = ArmPosition.DOWN;
            intake.setIntakePosition(desiredArm);
            timeout =0;
            iteration = 0;
        } else if ( (   desiredArm == ArmPosition.DOWN ) && timeout >= timeoutThreshold) {
            desiredArm = ArmPosition.HALF_UP;
            timeout = 0;
            iteration = 0;
            intake.setIntakePosition(desiredArm);
        }


        if( drive.isRobotFacingHub() && shooter.isShooterAtTargetRPM() ) {
            LEDS.startShooterShooting();
            feeder.startFeed();
        } else {
            LEDS.startShooterNonShooting();
            feeder.stopFeed();
        }
    }

    @Override
    public void initialize() {
        shooter.clearRPMOverride();
        shooter.setShooterEnabled( true );
        intake.setPivotSpeed( Constants.PIVOT_MAX_SPEED );
        intake.setIntakePosition( Intake.ArmPosition.HALF_UP );
        intake.runIntake();
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end( boolean interrupted ) {
        shooter.setShooterEnabled( false );
        feeder.stopFeed();
        intake.stopIntake();
        intake.setIntakePosition( 0 );
        LEDS.clearLED();
    }
}
