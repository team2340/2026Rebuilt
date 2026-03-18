package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.AnalogInput;
import edu.wpi.first.wpilibj.RobotController;

public class ThriftyAbsoluteEncoder {
    private AnalogInput encoder;
    private Rotation2d offset = new Rotation2d();

    public ThriftyAbsoluteEncoder(int id) {
        encoder = new AnalogInput(id);
    }

    public void setOffset(Rotation2d offset) {
        this.offset = offset;
    }

    public double getRawAbsolutePosition() {
        return encoder.getAverageVoltage() / RobotController.getVoltage5V();
    }

    public Rotation2d getAbsolutePosition() {
        double angle = Math.toRadians(360.0 * ( getRawAbsolutePosition() ) );
        if (angle < 0) {
            angle = Math.PI * 2 + angle;
        }
        return Rotation2d.fromRadians(angle);
    }

    public double getAbsolutePositionRadians() {
        return getAbsolutePosition().getRadians();
    }
}