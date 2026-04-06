package frc.robot.util;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import java.util.Optional;
import java.util.function.Supplier;

public class MatchUtils extends SubsystemBase {
    private double timeToNextShift = 0;

    private final Alert driverControllerNotConnected = new Alert( "Driver controller not connected!", Alert.AlertType.kError );
    private final Alert streamDeckNotConnected = new Alert( "Stream Deck not connected!", Alert.AlertType.kError );

    private final Supplier<Boolean> driverControllerConnectedSupplier;
    private final Supplier<Boolean> streamDeckConnectedSupplier;

    public MatchUtils( Supplier<Boolean> driverControllerConnectedSupplier, Supplier<Boolean> streamDeckConnectedSupplier ) {
        this.driverControllerConnectedSupplier = driverControllerConnectedSupplier;
        this.streamDeckConnectedSupplier = streamDeckConnectedSupplier;
    }

    @Override
    public void periodic() {
        Logger.recordOutput( "MatchUtils/IsHubActive", isHubActive() );
        Logger.recordOutput( "MatchUtils/TimeToNextShift", Math.round( timeToNextShift ) );

        driverControllerNotConnected.set( !driverControllerConnectedSupplier.get() );
        streamDeckNotConnected.set( !streamDeckConnectedSupplier.get() );
    }

    @AutoLogOutput
    public boolean isHubActive() {
        Optional<DriverStation.Alliance> alliance = DriverStation.getAlliance();
        // If we have no alliance, we cannot be enabled, therefore no hub.
        if (alliance.isEmpty()) {
            return false;
        }
        // Hub is always enabled in autonomous.
        if (DriverStation.isAutonomousEnabled()) {
            return true;
        }
        // At this point, if we're not teleop enabled, there is no hub.
        if (!DriverStation.isTeleopEnabled()) {
            return false;
        }

        // We're teleop enabled, compute.
        double matchTime = DriverStation.getMatchTime();
        String gameData = DriverStation.getGameSpecificMessage();
        // If we have no game data, we cannot compute, assume hub is active, as its likely early in teleop.
        if (gameData.isEmpty()) {
            return true;
        }
        boolean redInactiveFirst = false;
        switch (gameData.charAt(0)) {
            case 'R' -> redInactiveFirst = true;
            case 'B' -> redInactiveFirst = false;
            default -> {
                // If we have invalid game data, assume hub is active.
                return true;
            }
        }

        // Shift was is active for blue if red won auto, or red if blue won auto.
        boolean shift1Active = switch (alliance.get()) {
            case Red -> !redInactiveFirst;
            case Blue -> redInactiveFirst;
        };

        if (matchTime > 130) {
            // Transition shift, hub is active.
            return true;
        } else if (matchTime > 105) {
            // Shift 1
            timeToNextShift = matchTime - 105;
            return shift1Active;
        } else if (matchTime > 80) {
            timeToNextShift = matchTime - 80;
            // Shift 2
            return !shift1Active;
        } else if (matchTime > 55) {
            timeToNextShift = matchTime - 55;
            // Shift 3
            return shift1Active;
        } else if (matchTime > 30) {
            timeToNextShift = matchTime - 30;
            // Shift 4
            return !shift1Active;
        } else {
            // End game, hub always active.
            return true;
        }
    }
}
