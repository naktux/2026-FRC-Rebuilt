package frc.robot.subsystems;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.EmptyAnimation;
import com.ctre.phoenix6.controls.RainbowAnimation;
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

import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class LEDSubsystem extends SubsystemBase{
    private final CANdle kCandle = new CANdle(Constants.CANID.CANdle,Constants.CANivore);;
    private final int LEDEndIndex;
    public Animation0TypeValue animation = Animation0TypeValue.Empty;
    private Animation0TypeValue currentAnimation = Animation0TypeValue.Empty;
    private RGBWColor currentColor = new RGBWColor(0, 0, 0, 217);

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
        setCandle(new RGBWColor(0, 0, 0, 217), animation);
    }

    public void setCandle(RGBWColor color, Animation0TypeValue newAnimation) {
    // Only update if something actually changed
    if (this.currentAnimation != newAnimation || !this.currentColor.equals(color)) {
        this.currentAnimation = newAnimation;
        this.currentColor = color;
        updateHardware(); 
    }
    }
    private void updateHardware() {
        // Move the switch logic here so it only runs ONCE per change
        switch (currentAnimation) {
            case Empty:
                kCandle.setControl(new SolidColor(0, LEDEndIndex).withColor(currentColor));
                break;
            case Strobe:
                kCandle.setControl(new StrobeAnimation(0, LEDEndIndex).withColor(currentColor).withSlot(0));
                break;
            case Rainbow:
                kCandle.setControl(new RainbowAnimation(0, LEDEndIndex).withSlot(0));
                break;
             case Twinkle:
                kCandle.setControl(new TwinkleAnimation(0,LEDEndIndex).withColor(currentColor).withSlot(0));
                break;
            default:
                kCandle.setControl(new SolidColor(0, LEDEndIndex).withColor(new RGBWColor(0, 0, 0, 217)));
                break;
        }
    }

    @Override
    public void periodic() {
        SmartDashboard.putString("LED / Animation ", currentAnimation.toString());
         int r = Math.min(currentColor.Red + currentColor.White, 255);
        int g = Math.min(currentColor.Green + currentColor.White, 255);
        int b = Math.min(currentColor.Blue + currentColor.White, 255);
        Color exampleColor = new Color(r, g, b);
        SmartDashboard.putString("LED / Color", exampleColor.toHexString()); 
    }
    
    public CANdleSimState getSimState() {
        return kCandle.getSimState();
    }

    @Override
    public void simulationPeriodic() {
        kCandle.getSimState().setSupplyVoltage(RobotController.getBatteryVoltage());
    }
}
