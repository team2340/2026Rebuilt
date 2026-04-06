package frc.robot.subsystems.shooter;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import frc.robot.util.FlywheelVisualizer;
import frc.robot.util.SparkUtil;
import frc.robot.util.TunableSparkMaxClosedLoop;

public class ShooterIOSim implements ShooterIO{
    DCMotor motorSim = DCMotor.getNEO(2);
    SparkMax max = new SparkMax(10, SparkLowLevel.MotorType.kBrushless);
    SparkMaxSim sparkMaxSim = new SparkMaxSim( max, motorSim );
    FlywheelSim flywheelSim = new FlywheelSim( LinearSystemId.createFlywheelSystem( motorSim, .005, 1 ), motorSim );

    // Visualization
    FlywheelVisualizer shooterVisualizer = new FlywheelVisualizer("Shooter");

    TunableSparkMaxClosedLoop tunableSparkMaxClosedLoop = new TunableSparkMaxClosedLoop( "Shooter",
            0,
            Constants.SHOOTER_MAX_ACCELERATION,
            Constants.SHOOTER_kS,
            Constants.SHOOTER_kA,
            Constants.SHOOTER_kV,
            Constants.SHOOTER_kP,
            Constants.SHOOTER_kI,
            Constants.SHOOTER_kD);


    public ShooterIOSim() {
        SparkMaxConfig config = new SparkMaxConfig();
        config.closedLoop.pid( 0.00008, 0, 0.00001 ).feedForward.kV( .00208 ).kA( 0 );
        config.closedLoop.maxMotion.maxAcceleration( 5000 );
        config.idleMode( SparkBaseConfig.IdleMode.kCoast );

        SparkUtil.tryUntilOk( max, 10, () -> max.configure( config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters ));


    }

    @Override
    public void setShooterRPM( double rpm ) {
        if( rpm == 0 ){
            max.set( 0 );
        } else {
            max.getClosedLoopController().setSetpoint( rpm, SparkBase.ControlType.kMAXMotionVelocityControl );
        }
    }

    @Override
    public void updateInputs( ShooterIOInputs inputs ) {

        if( tunableSparkMaxClosedLoop.isChanged() ) {
            System.out.println("Changing Shooter Tuning Values");
        }

        inputs.isConnected = true;

        flywheelSim.setInput(  sparkMaxSim.getAppliedOutput() * RoboRioSim.getVInVoltage() );
        flywheelSim.update( 0.02 );

        sparkMaxSim.iterate( Units.radiansPerSecondToRotationsPerMinute( flywheelSim.getAngularVelocityRadPerSec() ), RoboRioSim.getVInVoltage(),0.02 );
        RoboRioSim.setVInVoltage( BatterySim.calculateDefaultBatteryLoadedVoltage( flywheelSim.getCurrentDrawAmps() ) );

        inputs.shooterRPM = flywheelSim.getAngularVelocityRPM();

        shooterVisualizer.setRPM( inputs.shooterRPM );
    }


}
