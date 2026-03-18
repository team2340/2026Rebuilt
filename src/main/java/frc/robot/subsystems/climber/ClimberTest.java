package frc.robot.subsystems.climber;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ClimberTest extends SubsystemBase {
    private SparkMax sparkMax = new SparkMax( 12, SparkLowLevel.MotorType.kBrushless );

    public ClimberTest() {
        SparkMaxConfig config = new SparkMaxConfig();
        config.idleMode( SparkBaseConfig.IdleMode.kBrake );
        sparkMax.configure( config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters );

    }

    public void up(){
        sparkMax.set(0.25);
    }

    public void down(){
        sparkMax.set(-0.25);
    }

    public void stop(){
        sparkMax.set(0);
    }
}
