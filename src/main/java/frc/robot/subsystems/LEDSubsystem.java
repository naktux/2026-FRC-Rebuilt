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
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.signals.StatusLedWhenActiveValue;
import com.ctre.phoenix6.signals.StripTypeValue;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class LEDSubsystem extends SubsystemBase{
    private final CANdle kCandle;
    private final int LEDEndIndex;

    public static enum animation{
        solid,
        strobe,
        rgbFade,
        rainbow,
        twinkle

    }


    public LEDSubsystem(){
        LEDEndIndex = 120; // CONFIGURE THIS
        kCandle = new CANdle(Constants.CANID.CANdle,Constants.CANivore);
        var CANdleConfig = new CANdleConfiguration();
        CANdleConfig.LED.StripType = StripTypeValue.RGB;
        CANdleConfig.LED.BrightnessScalar = 0.5;
        CANdleConfig.CANdleFeatures.StatusLedWhenActive = StatusLedWhenActiveValue.Disabled;
        kCandle.getConfigurator().apply(CANdleConfig);

        for (int i = 0; i < 8; ++i) {
            kCandle.setControl(new EmptyAnimation(i));
        }
    }

    public void setCandle(RGBWColor color, animation animation){
        switch (animation){
            case solid:
                kCandle.setControl(new SolidColor(0, LEDEndIndex).withColor(color)); //amount of LEDs
                break;
            
            case strobe:
                kCandle.setControl(new StrobeAnimation(0, LEDEndIndex).withColor(color)); //amount of LEDs
                break;

            case rgbFade:
                kCandle.setControl(new SingleFadeAnimation(0, LEDEndIndex).withColor(color)); //amount of LEDs
                break;

            case rainbow:
                kCandle.setControl(new RainbowAnimation(0, LEDEndIndex));
                break;

            case twinkle:
                kCandle.setControl(new TwinkleAnimation(0,LEDEndIndex).withColor(color));
        }
    }
}
