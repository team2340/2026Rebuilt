package frc.robot.subsystems.climber;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class ClimberIOSim implements ClimberIO {
    DCMotor motorSim = DCMotor.getNEO(1);
    SparkMax max = new SparkMax(12, SparkLowLevel.MotorType.kBrushless);
    SparkMaxSim sparkMaxSim = new SparkMaxSim( max, motorSim );
    ElevatorSim elevatorSim = new ElevatorSim( motorSim, 10, 3, 0.1, 0, 1, true, 0 );


    Mechanism2d mech = new Mechanism2d(2, 2);
    MechanismRoot2d root = mech.getRoot("climber", 2, 0);
    MechanismLigament2d elevatorMechanism = root.append( new MechanismLigament2d( "climber", 0, 90 ) );

    public ClimberIOSim() {
        SmartDashboard.putData("climber", mech);
    }
    @Override
    public void updateInputs( ClimberIOInputs inputs ) {
        elevatorSim.setInput( sparkMaxSim.getAppliedOutput() * RoboRioSim.getVInVoltage() );
        elevatorSim.update( 0.02 );

        sparkMaxSim.iterate( Units.radiansPerSecondToRotationsPerMinute( elevatorSim.getVelocityMetersPerSecond() ), RoboRioSim.getVInVoltage(),0.02 );
        RoboRioSim.setVInVoltage( BatterySim.calculateDefaultBatteryLoadedVoltage( elevatorSim.getCurrentDrawAmps() ) );

        inputs.currentElevatorPosition = elevatorSim.getPositionMeters() * 100;

        inputs.isTopLimitSwitchActivated = inputs.currentElevatorPosition >= 100;
        inputs.isBottomLimitSwitchActivated = inputs.currentElevatorPosition <= 0;
        inputs.currentElevatorVelocity = max.getEncoder().getVelocity();

        elevatorMechanism.setLength( elevatorSim.getPositionMeters() );
    }

    @Override
    public void setElevatorSpeed( double speed ) {
        max.set( speed );
    }

    @Override
    public void setElevatorVoltage( double voltage ) {
        max.setVoltage( voltage );
    }
}
