package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.LEDS;
import frc.robot.subsystems.intake.Intake;

public class IntakeFuel extends Command {
    private Intake intake;

    public IntakeFuel( Intake intake) {
        this.intake = intake;
    }

    @Override
    public void initialize() {
        intake.setIntakePosition( Intake.ArmPosition.DOWN );
        intake.runIntake();
    }

    @Override
    public void execute() {
        LEDS.startIntake();
    }

    @Override
    public void end( boolean interrupted ) {
        intake.stopIntake();
        LEDS.clearLED();
    }
}
