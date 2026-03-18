package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.ADIS16470_IMU;

import java.util.Queue;

public class GyroIOADIS16470 implements GyroIO {
    private final ADIS16470_IMU gyro = new ADIS16470_IMU();
    private final Queue<Double> yawPositionQueue;
    private final Queue<Double> yawTimestampQueue;


    public GyroIOADIS16470() {
        factoryDefault();
        yawTimestampQueue = SparkOdometryThread.getInstance().makeTimestampQueue();
        yawPositionQueue = SparkOdometryThread.getInstance().registerSignal(gyro::getAngle);
    }

    /**
     * Reset IMU to factory default.
     */
    public void factoryDefault()
    {
        gyro.calibrate();
    }

    @Override
    public void updateInputs( GyroIOInputs inputs ) {
        inputs.connected = gyro.isConnected();
        inputs.yawPosition = Rotation2d.fromDegrees(gyro.getAngle());
        inputs.yawVelocityRadPerSec = Units.degreesToRadians(gyro.getRate());

        inputs.odometryYawTimestamps =
                yawTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
        inputs.odometryYawPositions =
                yawPositionQueue.stream()
                        .map((Double value) -> Rotation2d.fromDegrees(value))
                        .toArray(Rotation2d[]::new);
        yawTimestampQueue.clear();
        yawPositionQueue.clear();
    }
}
