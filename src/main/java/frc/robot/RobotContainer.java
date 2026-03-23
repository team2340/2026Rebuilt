// Copyright (c) 2021-2025 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.*;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.commands.*;
import frc.robot.subsystems.LEDS;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.climber.ClimberIO;
import frc.robot.subsystems.climber.ClimberIOSparkMax;
import frc.robot.subsystems.drive.*;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.feeder.FeederIO;
import frc.robot.subsystems.feeder.FeederIOSim;
import frc.robot.subsystems.feeder.FeederIOSparkMax;
import frc.robot.subsystems.intake.*;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterIO;
import frc.robot.subsystems.shooter.ShooterIOSim;
import frc.robot.subsystems.shooter.ShooterIOSparkMax;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import frc.robot.util.MatchUtils;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

import static frc.robot.subsystems.vision.VisionConstants.*;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final Drive drive;
  private final Vision vision;
  private final Shooter shooter;
  private final Feeder feeder;
  private final Intake intake;
  private final Climber climber;
  private final LEDS leds;

  // Controller
  private final CommandXboxController controller = new CommandXboxController(0);
  private final CommandJoystick streamDeck = new CommandJoystick(1);
  // Dashboard inputs
  public static LoggedDashboardChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    CameraServer.startAutomaticCapture();
    MatchUtils matchUtils = new MatchUtils( controller::isConnected, streamDeck::isConnected );

    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        drive = new Drive(
                new GyroIONavx2(),
                //new GyroIOADIS16470(),
                new ModuleIOSpark(0),
                new ModuleIOSpark(1),
                new ModuleIOSpark(2),
                new ModuleIOSpark(3));

        vision = new Vision(
                drive::addVisionMeasurement,
                new VisionIOPhotonVision(camera0Name, robotToCamera0),
                new VisionIOPhotonVision(camera1Name, robotToCamera1));

        shooter = new Shooter( drive, new ShooterIOSparkMax() );

        feeder = new Feeder( new FeederIOSparkMax() );

        intake = new Intake( new IntakeIOSparkMax() );

        climber = new Climber( new ClimberIOSparkMax() );
        leds = new LEDS(drive);
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive = new Drive(
                new GyroIO() {},
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim());
        leds = new LEDS(drive);

        vision = new Vision(
                drive::addVisionMeasurement,
                new VisionIOPhotonVisionSim(camera0Name, robotToCamera0, drive::getPose ),
                new VisionIOPhotonVisionSim(camera1Name, robotToCamera1, drive::getPose ));

        shooter = new Shooter( drive, new ShooterIOSim() );

        feeder = new Feeder( new FeederIOSim() );

        intake = new Intake( new IntakeIOSim() );

        climber = new Climber( new ClimberIO() {} );
        break;

      default:
        // Replayed robot, disable IO implementations
        drive = new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        vision = new Vision(drive::addVisionMeasurement, new VisionIO() {}, new VisionIO() {});

        shooter = new Shooter( drive, new ShooterIO() {});

        feeder = new Feeder( new FeederIO() {} );

        intake = new Intake( new IntakeIO() {} );

        climber = new Climber( new ClimberIO() {} );
        leds = new LEDS(drive);
        break;
    }

    NamedCommands.registerCommand( "Shoot", Commands.deadline(
            new WaitCommand( 5 ),
            DriveCommands.rotateToHubCommand( drive ),
            new Shoot( shooter, drive, feeder, intake )
    ) );
    NamedCommands.registerCommand( "Intake", new IntakeFuel( intake ) );

    NamedCommands.registerCommand("Prep Climb", Commands.parallel(
      new ClimberDeploy( climber ),
      new ClearShooter( shooter, feeder, intake )
    ));

    NamedCommands.registerCommand("Climb", new Climb(climber));
    
    drive.buildAutoConfig();

    // Set up auto routines
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

    // Set up SysId routines
    /*autoChooser.addOption( "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.addOption( "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.addOption( "Drive SysId (Quasistatic Forward)", drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption( "Drive SysId (Quasistatic Reverse)", drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption( "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption( "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));
     */

    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    drive.setDefaultCommand(
            DriveCommands.joystickDrive(
                    drive,
                    () -> -controller.getLeftY(),
                    () -> -controller.getLeftX(),
                    () -> -controller.getRightX(),
                    () -> controller.getHID().getLeftBumperButton(),
                    () -> controller.getRightTriggerAxis() > 0.1,
                    () -> controller.getLeftTriggerAxis() > 0.1
            )
    );
    controller.pov( 0 ).whileTrue( DriveCommands.joystickDriveAtAngle( drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get() == DriverStation.Alliance.Red ? Rotation2d.fromDegrees( 180 ) : Rotation2d.fromDegrees( 0 ),
            () -> controller.getLeftTriggerAxis() > 0.1 || controller.getRightTriggerAxis() > 0.1
            ) );
    controller.pov( 90 ).whileTrue( DriveCommands.joystickDriveAtAngle( drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get() == DriverStation.Alliance.Red ? Rotation2d.fromDegrees( 90 ) : Rotation2d.fromDegrees( 270 ),
            () -> controller.getLeftTriggerAxis() > 0.1 || controller.getRightTriggerAxis() > 0.1
    ) );
    controller.pov( 180 ).whileTrue( DriveCommands.joystickDriveAtAngle( drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get() == DriverStation.Alliance.Red ? Rotation2d.fromDegrees( 0 ) : Rotation2d.fromDegrees( 180 ),
            () -> controller.getLeftTriggerAxis() > 0.1 || controller.getRightTriggerAxis() > 0.1
    ) );
    controller.pov( 270 ).whileTrue( DriveCommands.joystickDriveAtAngle( drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get() == DriverStation.Alliance.Red ? Rotation2d.fromDegrees( 270 ) : Rotation2d.fromDegrees( 90 ),
            () -> controller.getLeftTriggerAxis() > 0.1 || controller.getRightTriggerAxis() > 0.1
    ) );

    controller.leftBumper().whileTrue( new Shoot( shooter, drive, feeder, intake ) );

    controller.rightBumper().whileTrue( new IntakeFuel( intake ) );

    controller.y().onTrue( new InstantCommand( () -> intake.setIntakePosition( Intake.ArmPosition.UP ) ) );

    controller.a().onTrue( new InstantCommand(() -> intake.runIntakeReverse())).onFalse( new InstantCommand( () -> intake.stopIntake()));

    // Stream Deck Functions

    // Trim shooter up
    Command trimShooterUp = new InstantCommand( () -> shooter.trimUp( 50 ) );
    streamDeck.button( 1 ).onTrue( trimShooterUp );

    // Trim shooter down
    Command trimShooterDown = new InstantCommand( () -> shooter.trimDown( 50 ) );
    streamDeck.button( 2 ).onTrue( trimShooterDown );

    // Prep for climb
    Command prepForClimbCommand = Commands.parallel(
      new ClimberDeploy( climber ),
      new ClearShooter( shooter, feeder, intake )
    );
    streamDeck.button( 3 ).whileTrue( prepForClimbCommand );

    // Climb
    Command climb = new Climb( climber );
    streamDeck.button( 4 ).whileTrue( climb );

    // Latch
    Command latch = new Latch( climber );
    streamDeck.button( 5 ).onTrue( Commands.race(
            latch,
            new WaitCommand( 1 )
    )).onFalse( new InstantCommand( climber::stopLatch ) );

    streamDeck.button( 7 ).onTrue( new InstantCommand( climber::goToTopPosition ) ).onFalse( new InstantCommand( climber::stopElevator ) );
    streamDeck.button( 6 ).onTrue( new InstantCommand( climber::goToBottomPosition ) ).onFalse( new InstantCommand( climber::stopElevator ) );


  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }

  public void setPivotOnInit() {
    intake.setIntakePosition(0);
  }
}
