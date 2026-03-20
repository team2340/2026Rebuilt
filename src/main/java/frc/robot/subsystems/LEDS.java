package frc.robot.subsystems;



import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.proto.Geometry2D;
import edu.wpi.first.units.TimeUnit;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.LEDPattern.GradientType;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotContainer;
import frc.robot.subsystems.drive.Drive;
import org.json.simple.parser.ParseException;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

import java.io.IOException;
import java.util.List;
import java.util.Map;
import java.util.Optional;

import static edu.wpi.first.units.Units.*;

public class LEDS extends SubsystemBase {
    private static final AddressableLED led = new AddressableLED(0);
    private static final AddressableLEDBuffer buffer = new AddressableLEDBuffer(63);
    private final Drive drive;
    private static boolean runningNonDefault = false;
    Field2d field = new Field2d();

    public LEDS( Drive drive){
        led.setLength(63);
        this.drive = drive;
        SmartDashboard.putData( "AutoField", field );
    }

    public static void startShooterNonShooting() {
        LEDPattern base = LEDPattern.gradient( GradientType.kContinuous, Color.kRed, Color.kBlue);
        LEDPattern pattern = base.scrollAtRelativeSpeed(Percent.per(Second).of(100));
        // Apply the LED pattern to the data buffer
        pattern.applyTo(buffer);
        runningNonDefault = true;
    }

    public static void startShooterShooting() {
        LEDPattern base = LEDPattern.gradient( GradientType.kContinuous, Color.kGreen, Color.kGreen);
        LEDPattern pattern = base.blink(Second.of( 0.08 ));
        // Apply the LED pattern to the data buffer
        pattern.applyTo(buffer);
        runningNonDefault = true;
    }

    public static void startIntake() {
        LEDPattern base = LEDPattern.rainbow(255, 255);
        LEDPattern pattern = base.scrollAtRelativeSpeed(Percent.per(Second).of(75));
        // Apply the LED pattern to the data buffer
        pattern.applyTo(buffer);
        runningNonDefault = true;
    }

    public static void clearLED() {
        runningNonDefault = false;
    }

    @Override
    public void periodic() {
        try{
            if( !runningNonDefault ) {
                if( DriverStation.isEnabled() ) {
                    LEDPattern base = LEDPattern.gradient(GradientType.kDiscontinuous, Color.kMediumPurple, Color.kMediumPurple);
                    LEDPattern pattern = base.breathe(Seconds.of(1));
                    // Apply the LED pattern to the data buffer
                    pattern.applyTo(buffer);

                } else {
                    boolean isAtStartingPosition = false;
                    // If there is an auto selected figure out its desired position
                    LoggedDashboardChooser<Command> chooser = RobotContainer.autoChooser;
                    if( chooser != null && chooser.get() != null && !chooser.get().getName().equals( "InstantCommand" ) ) {
                        try {
                            List<PathPlannerPath> paths = PathPlannerAuto.getPathGroupFromAutoFile( chooser.get().getName() );
                            if( !paths.isEmpty() ) {
                                Optional<Pose2d> startingPose = paths.get(0).getStartingHolonomicPose();
                                if( startingPose.isPresent() ) {
                                    if( DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get() == DriverStation.Alliance.Red ) {
                                        startingPose = Optional.of( FlippingUtil.flipFieldPose( startingPose.get() ) );
                                    }
                                    Pose2d pose = startingPose.get();
                                    Pose2d robotPose = drive.getPose();

                                    double distanceFromTarget = pose.getTranslation().getDistance( robotPose.getTranslation() );
                                    double rotationDistanceFromTarget = Math.abs(pose.getRotation().minus( robotPose.getRotation() ).getDegrees());

                                    field.getObject( "AutoPose" ).setPose( pose );
                                    field.setRobotPose( robotPose );

                                    if( distanceFromTarget < 1.0 && rotationDistanceFromTarget < 30 ){
                                        isAtStartingPosition = true;
                                    }
                                }
                            }
                        } catch( IOException | ParseException ignored ) {}
                    }


                    Color color = Color.kPurple;
                    if( DriverStation.getAlliance().isPresent() ) {
                        color = DriverStation.getAlliance().get() == DriverStation.Alliance.Blue ? Color.kBlue : Color.kRed;
                    }

                    LEDPattern base = LEDPattern.gradient(GradientType.kDiscontinuous, color, color);
                    LEDPattern pattern = base.breathe(Seconds.of(4));
                    // Apply the LED pattern to the data buffer

                    if( isAtStartingPosition ) {
                        base.applyTo( buffer );
                    } else {
                        pattern.applyTo( buffer );
                    }
                }

            }

            led.setData(buffer);
            led.start();
        } catch( Exception e ) {
            // We don't want the whole robot to fail just because of the LEDs
        }
    }
    
}
