package frc.robot.util;

import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class FlywheelVisualizer {
    private final Mechanism2d mech;
    private final MechanismLigament2d spoke;
    private final MechanismLigament2d spoke2;
    private double angle = 0;

    public FlywheelVisualizer(String name) {
        mech = new Mechanism2d(3, 3);

        MechanismRoot2d root = mech.getRoot(name, 1.5, 1.5);

        // Length = radius of flywheel visual
        spoke = root.append(new MechanismLigament2d(name + "-spoke", 1.0, 0));
        spoke2 = root.append( new MechanismLigament2d( name + "-spoke2", 1.0, -180 ) );
        SmartDashboard.putData(name, mech);
    }

    public void setRPM(double rpm){
        // Convert RPM -> degrees per loop
        double degreesPerSecond = rpm * 360.0 / 60.0;
        // Assuming 20ms loop
        angle += degreesPerSecond * 0.02;
        spoke.setAngle(angle);
        spoke2.setAngle( angle - 180 );

    }
}
