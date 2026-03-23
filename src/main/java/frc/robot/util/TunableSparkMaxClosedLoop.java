package frc.robot.util;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * Adds settings to the /Tuning/ table for kS, kV, kA, kP, kI, kD
 */
public class TunableSparkMaxClosedLoop {

    private final LoggedNetworkNumber tuningMaxSpeed;
    private final LoggedNetworkNumber tuningMaxAccel;
    private final LoggedNetworkNumber tuningkS;
    private final LoggedNetworkNumber tuningkA;
    private final LoggedNetworkNumber tuningkV;
    private final LoggedNetworkNumber tuningkP;
    private final LoggedNetworkNumber tuningkI;
    private final LoggedNetworkNumber tuningkD;

    private double currentMaxSpeed;
    private double currentMaxAccel;
    private double currentkS;
    private double currentkA;
    private double currentkV;
    private double currentkP;
    private double currentkI;
    private double currentkD;

    public TunableSparkMaxClosedLoop(String name, double maxSpeed, double maxAccel, double kS, double kA, double kV, double kP, double kI, double kD) {
        tuningMaxSpeed = new LoggedNetworkNumber( "/Tuning/" + name + "/MaxSpeed", maxSpeed );
        tuningMaxAccel = new LoggedNetworkNumber( "/Tuning/" + name + "/MaxAccel", maxAccel );
        tuningkS = new LoggedNetworkNumber( "/Tuning/" + name + "/kS", kS );
        tuningkA = new LoggedNetworkNumber( "/Tuning/" + name + "/kA", kA );
        tuningkV = new LoggedNetworkNumber( "/Tuning/" + name + "/kV", kV );
        tuningkP = new LoggedNetworkNumber( "/Tuning/" + name + "/kP", kP );
        tuningkI = new LoggedNetworkNumber( "/Tuning/" + name + "/kI", kI );
        tuningkD = new LoggedNetworkNumber( "/Tuning/" + name + "/kD", kD );

        System.out.println(tuningkP.get());
        currentMaxSpeed = tuningMaxSpeed.get();
        currentMaxAccel = tuningMaxAccel.get();
        currentkS = tuningkS.get();
        currentkA = tuningkA.get();
        currentkV = tuningkV.get();
        currentkP = tuningkP.get();
        currentkI = tuningkI.get();
        currentkD = tuningkD.get();
    }

    public boolean isChanged() {
        if( tuningMaxSpeed.get() != currentMaxSpeed ||
            tuningMaxAccel.get() != currentMaxAccel ||
            tuningkS.get() != currentkS ||
            tuningkA.get() != currentkA ||
            tuningkV.get() != currentkV ||
            tuningkP.get() != currentkP ||
            tuningkI.get() != currentkI ||
            tuningkD.get() != currentkD

        ) {
            currentMaxSpeed = tuningMaxSpeed.get();
            currentMaxAccel = tuningMaxAccel.get();
            currentkS = tuningkS.get();
            currentkA = tuningkA.get();
            currentkV = tuningkV.get();
            currentkP = tuningkP.get();
            currentkI = tuningkI.get();
            currentkD = tuningkD.get();

            return true;
        } else {
            return false;
        }
    }

    public double getMaxSpeed() {
        return currentMaxSpeed;
    }

    public double getMaxAccel() {
        return currentMaxAccel;
    }

    public double getkS() {
        return currentkS;
    }

    public double getkA() {
        return currentkA;
    }

    public double getkV() {
        return currentkV;
    }

    public double getkP() {
        return currentkP;
    }

    public double getkI() {
        return currentkI;
    }

    public double getkD() {
        return currentkD;
    }
}
