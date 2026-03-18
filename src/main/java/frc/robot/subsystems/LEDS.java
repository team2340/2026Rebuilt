package frc.robot.subsystems;



import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.units.TimeUnit;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.LEDPattern.GradientType;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class LEDS extends SubsystemBase {
    AddressableLED led = new AddressableLED(0);
    AddressableLEDBuffer buffer = new AddressableLEDBuffer(63);

    public LEDS(){
        led.setLength(63);
        LEDPattern red = LEDPattern.gradient(GradientType.kDiscontinuous, Color.kBlue, Color.kPink);
        red.breathe(Seconds.of(2));
        red.applyTo(buffer);
        led.setData(buffer);

        led.start();

    }
    @Override
    public void periodic() {
        if( DriverStation.isEnabled() ){
            LEDPattern red = LEDPattern.gradient(GradientType.kDiscontinuous, Color.kSeaGreen, Color.kPink);
            red.breathe(Seconds.of(2));
            red.applyTo(buffer);

            led.start();
        } else {
            //Disabled
            LEDPattern red = LEDPattern.gradient(GradientType.kDiscontinuous, Color.kBlue, Color.kPink);
            red.breathe(Seconds.of(2));
            red.applyTo(buffer);
            led.setData(buffer);

            led.start();
        }

        led.setData(buffer);

    }
    
}
