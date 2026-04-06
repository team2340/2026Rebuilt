// Copyright (c) 2021-2025 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.RobotBase;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static final Pose2d RED_HUB_POSE = new Pose2d(11.92 ,4.013 , Rotation2d.kZero);
  public static final Pose2d BLUE_HUB_POSE = new Pose2d(4.63 ,4.013 , Rotation2d.k180deg);
  public static final Pose2d RED_ALLIANCE_ZONE_POSE_1 = new Pose2d(15.0 ,1.5 , Rotation2d.k180deg);
  public static final Pose2d RED_ALLIANCE_ZONE_POSE_2 = new Pose2d(15.0 ,6.3 , Rotation2d.k180deg);
  public static final Pose2d BLUE_ALLIANCE_ZONE_POSE_1 = new Pose2d(2.2 ,1.5 , Rotation2d.kZero);
  public static final Pose2d BLUE_ALLIANCE_ZONE_POSE_2 = new Pose2d(2.2 ,6.3 , Rotation2d.kZero);

  // Tolerance of how far off the robot can be to the desired angle pointing to the hub. If this number is higher,
  // then the robot can be further pointed away from the hub before the shooter turns on
  public static Rotation2d HUB_ANGLE_TOLERANCE = Rotation2d.fromDegrees( 3 );

  public static final double AUTO_ROTATE_ANGLE_OFFSET = Rotation2d.k180deg.getRadians();

  public static final double FEEDER_kS = 0.0000;
  public static final double FEEDER_kV = 0.0022;
  public static final double FEEDER_kA = 0;
  public static final double FEEDER_kP = 0.0003;
  public static final double FEEDER_kI = 0;
  public static final double FEEDER_kD = 0.00001;
  public static final double FEEDER_MAX_ACCELERATION = 10000;

  public static final double CLIMBER_kS = 0;
  public static final double CLIMBER_kV = 0.0;
  public static final double CLIMBER_kG = 1.35;
  public static final double CLIMBER_kP = 0.35;
  public static final double CLIMBER_kI = 0;
  public static final double CLIMBER_kD = 0.03;
  public static final double CLIMBER_MAX_ACCELERATION = 1000;

  public static final double SHOOTER_kS = 0.0;
  public static final double SHOOTER_kV = 0.0023;
  public static final double SHOOTER_kA = 0;
  public static final double SHOOTER_kP = 0.001;
  public static final double SHOOTER_kI = 0;
  public static final double SHOOTER_kD = 0.000;
  public static final double SHOOTER_MAX_ACCELERATION = 3000;
  public static final double SHOOTER_IS_AT_RPM_THRESHOLD = 200; // The deviation from the desired RPM that the shooter can be to be considered "ready to shoot"
  public static final InterpolatingDoubleTreeMap SHOOTER_DISTANCE_TO_RPM_TABLE = new InterpolatingDoubleTreeMap();
  static {
    // First value is distance in meters, second value is the RPM that the robot can score in
    /* RIT Values
    SHOOTER_DISTANCE_TO_RPM_TABLE.put(0.0, 1000.0);
    SHOOTER_DISTANCE_TO_RPM_TABLE.put(2.72, 2100.0);
    SHOOTER_DISTANCE_TO_RPM_TABLE.put(3.77, 2610.0);
    SHOOTER_DISTANCE_TO_RPM_TABLE.put(5.0, 3250.0);
     */

    /* Albany Values */
    SHOOTER_DISTANCE_TO_RPM_TABLE.put(2.05, 2320.0);
    SHOOTER_DISTANCE_TO_RPM_TABLE.put(2.36, 2600.0);
    SHOOTER_DISTANCE_TO_RPM_TABLE.put(3.58, 3100.0);
    SHOOTER_DISTANCE_TO_RPM_TABLE.put(5.02, 3600.0);


  }


  public static final double PIVOT_kP = 60;
  public static final double PIVOT_kI = 0;
  public static final double PIVOT_kD = 0.1;

  public static final double PIVOT_kS = 0;
  public static final double PIVOT_kG = 0.25;
  public static final double PIVOT_kV = 0.0005;

  public static final double PIVOT_MAX_SPEED = 15;
  public static final double PIVOT_MAX_ACCEL = 20;

  public static final double PIVOT_CLEAR_SPEED = 1;

  public static final double CLIMBER_CLIMB_POSITION = 17;

  public static final double SHOOT_ON_THE_MOVE_LEAD_ANGLE_FACTOR = 0.2;
  public static final double SHOOT_ON_THE_MOVE_RPM_FACTOR = 200;
}
