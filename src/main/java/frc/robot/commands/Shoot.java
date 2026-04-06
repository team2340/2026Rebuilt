package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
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
    double timeoutThreshold = 90;
    int iterations = 0;
    private double timeSinceLastRun = 0;

    public Shoot( Shooter shooter, Drive drive, Feeder feeder, Intake intake ){
        this.shooter = shooter;
        this.drive = drive;
        this.feeder = feeder;
        this.intake = intake;
    }


    @Override
    public void execute() {
        jostle1();

        if( drive.isRobotFacingHub() && shooter.isShooterAtTargetRPM() ) {
            LEDS.startShooterShooting();
            feeder.startFeed();
        } else {
            LEDS.startShooterNonShooting();
            feeder.stopFeed();
        }
    }


    private void jostle2(){
        timeout += 1;

        if( iterations > 5 ) {
            iterations = 5;
        }
        double iterationOffset = (double) iterations / 50;


        // Jostle the intake and box so the fuel can be sent through
        if( timeout >= 0 ) {
            if( timeout % 50 == 0 && timeout < timeoutThreshold ) {
                if( desiredArm == ArmPosition.DOWN ) {
                    desiredArm = ArmPosition.SMALL_UP;
                    intake.setIntakePosition( desiredArm.encoderPosition - iterationOffset );
                } else if( desiredArm == ArmPosition.SMALL_UP || desiredArm == ArmPosition.HALF_UP) {
                    desiredArm = ArmPosition.DOWN;
                    intake.setIntakePosition( desiredArm.encoderPosition - iterationOffset );
                }
            } else if( (desiredArm == ArmPosition.HALF_UP ) && timeout >= timeoutThreshold ) {
                desiredArm = ArmPosition.DOWN;
                intake.setIntakePosition(desiredArm.encoderPosition - iterationOffset);
                timeout = 0;
                iterations += 1;
            } else if ( (desiredArm == ArmPosition.DOWN || desiredArm == ArmPosition.SMALL_UP ) && timeout >= timeoutThreshold) {
                desiredArm = ArmPosition.HALF_UP;
                timeout = 0;
                iterations += 1;
                intake.setIntakePosition(desiredArm.encoderPosition - iterationOffset);
            }
        }

    }

    private void jostle1(){
        timeout += 1;

        // Jostle the intake and box so the fuel can be sent through
        if( timeout >= 0 ) {
            if( timeout % 25 == 0 && timeout < timeoutThreshold ) {
                if( desiredArm == ArmPosition.DOWN ) {
                    desiredArm = ArmPosition.SMALL_UP;
                    intake.setIntakePosition( desiredArm );
                } else if( desiredArm == ArmPosition.SMALL_UP || desiredArm == ArmPosition.HALF_UP ) {
                    desiredArm = ArmPosition.DOWN;
                    intake.setIntakePosition( desiredArm );
                }
            } else if( ( desiredArm == ArmPosition.HALF_UP ) && timeout >= timeoutThreshold ) {
                desiredArm = ArmPosition.DOWN;
                intake.setIntakePosition( desiredArm );
                timeout = 0;
            } else if( ( desiredArm == ArmPosition.DOWN || desiredArm == ArmPosition.SMALL_UP ) && timeout >= timeoutThreshold ) {
                desiredArm = ArmPosition.HALF_UP;
                timeout = 0;
                intake.setIntakePosition( desiredArm );
            }
        }
    }

    @Override
    public void initialize() {
        timeout = 0;

        if( Timer.getFPGATimestamp() - timeSinceLastRun > 10) {
            // Reset iterations for jostle2
            iterations = 0;
        }
        timeSinceLastRun = Timer.getFPGATimestamp();

        shooter.clearRPMOverride();
        shooter.setShooterEnabled( true );
        intake.setPivotSpeed( Constants.PIVOT_MAX_SPEED );
        intake.setIntakePosition( ArmPosition.SMALL_UP );
        intake.runIntake();
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end( boolean interrupted ) {
        timeSinceLastRun = Timer.getFPGATimestamp();
        shooter.setShooterEnabled( false );
        feeder.stopFeed();
        intake.stopIntake();
        intake.setIntakePosition( 0 );
        LEDS.clearLED();
    }
}
