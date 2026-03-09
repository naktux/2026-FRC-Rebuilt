package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.EmptyAnimation;
import com.ctre.phoenix6.controls.RainbowAnimation;
import com.ctre.phoenix6.controls.RgbFadeAnimation;
import com.ctre.phoenix6.controls.SingleFadeAnimation;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.controls.StrobeAnimation;
import com.ctre.phoenix6.controls.TwinkleAnimation;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.Animation0TypeValue;
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.signals.StatusLedWhenActiveValue;
import com.ctre.phoenix6.signals.StripTypeValue;
import com.ctre.phoenix6.sim.CANdleSimState;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.AddressableLEDSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class LEDSubsystem extends SubsystemBase{
    private final CANdle kCandle = new CANdle(Constants.CANID.CANdle,Constants.CANivore);;
    private final int LEDEndIndex;

    public Animation0TypeValue animation = Animation0TypeValue.Empty;
    private Animation0TypeValue currentAnimation = Animation0TypeValue.Empty;
    private final SolidColor[] m_colors = new SolidColor[] { };

    public LEDSubsystem(){
        LEDEndIndex = 28; // CONFIGURE THIS
        var CANdleConfig = new CANdleConfiguration();
        CANdleConfig.LED.StripType = StripTypeValue.RGB;
        CANdleConfig.LED.BrightnessScalar = 0.5;
        CANdleConfig.CANdleFeatures.StatusLedWhenActive = StatusLedWhenActiveValue.Disabled;
        
        kCandle.getConfigurator().apply(CANdleConfig);
        for (int i = 0; i < 8; ++i) {
            kCandle.setControl(new EmptyAnimation(i));
        }
    }

    public void setCandle(RGBWColor color, Animation0TypeValue animation) {
        int r = Math.min(color.Red + color.White, 255);
        int g = Math.min(color.Green + color.White, 255);
        int b = Math.min(color.Blue + color.White, 255);
        Color exampleColor = new Color(r, g, b);
        SmartDashboard.putString("LED / Color", exampleColor.toHexString());
        SmartDashboard.putString("LED / Animation ", animation.toString());
        if (currentAnimation != animation){
            currentAnimation = animation;
            switch (animation){
                case Empty:
                    kCandle.setControl(new SolidColor(0, LEDEndIndex).withColor(color)); //amount of LEDs
                    break;
                
                case Strobe:
                    kCandle.setControl(new StrobeAnimation(0, LEDEndIndex).withColor(color).withSlot(0)); //amount of LEDs
                    break;

                case SingleFade:
                    kCandle.setControl(new SingleFadeAnimation(0, LEDEndIndex).withColor(color).withSlot(0)); //amount of LEDs
                    break;

                case Rainbow:
                    kCandle.setControl(new RainbowAnimation(0, LEDEndIndex).withSlot(0));
                    break;

                case Twinkle:
                    kCandle.setControl(new TwinkleAnimation(0,LEDEndIndex).withColor(color).withSlot(0));
                    break;
                default:
                    kCandle.setControl(new SolidColor(0, LEDEndIndex).withColor(color)); //amount of LEDs
                    break;
            }
        }
    }


    public CANdleSimState getSimState() {
        return kCandle.getSimState();
    }

    @Override
    public void simulationPeriodic() {
        kCandle.getSimState().setSupplyVoltage(RobotController.getBatteryVoltage());
    }
}
