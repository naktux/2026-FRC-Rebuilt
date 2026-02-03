package frc.robot.subsystems;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.signals.RGBWColor;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands.*;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.HoodShooter.ShooterSubsystem;
import frc.robot.subsystems.HoodShooter.ShotCalculator;
import frc.robot.subsystems.LEDSubsystem.animation;


public class SuperStructure extends SubsystemBase{
    public static final RGBWColor kGreen = new RGBWColor(0,217,0,0);
    public static final RGBWColor kWhite = new RGBWColor(0,0,0,217);
    public static final RGBWColor kBlue = new RGBWColor(0,0,217,0);
    public static final RGBWColor kRed = new RGBWColor(217,0,0,0);
    public static final RGBWColor kPurple = new RGBWColor(217,0,217,0);

    public enum ShooterStates{
        HOME,
        AIMING,
        SHOOTING,
        TEST,
        IDLE,
        REZERO
    }

    public enum HopperStates{
        OFF,
        FEED,
    }

    public enum IntakeStates{
        START_POS,
        HOME,
        INTAKE_DEPLOYED,
        INTAKE_ACTIVE,
        INTAKE_OFF,
        SHOOTING,
        SHOOTING_INTAKE
    }

    public enum DriveStates{
        FIELD,
        AIMING,
        SOTF
    }

    public enum ClimbStates{
        HOME,
        EXTENDED,
        RETRACTED,
        REZERO,
        TEST
    }




    // References to the real subsystems
    private final IntakeSubsystem m_intake;
    private final ShooterSubsystem m_shooter;
    private final ClimberSubsystem m_climber;
    private final CommandSwerveDrivetrain m_drive;
    private final HopperSubsystem m_hopper;
    private final LEDSubsystem m_LED;


    private ShooterStates shooterState = ShooterStates.HOME;
    private HopperStates hopperState = HopperStates.OFF;
    private IntakeStates intakeState = IntakeStates.START_POS;
    private DriveStates driveState = DriveStates.FIELD;
    private ClimbStates climbStates = ClimbStates.HOME;

    public SuperStructure(IntakeSubsystem intake, ShooterSubsystem shooter, CommandSwerveDrivetrain drive, ClimberSubsystem climb, HopperSubsystem hopper, LEDSubsystem LED) {
        this.m_intake = intake;
        this.m_shooter = shooter;
        this.m_drive = drive;
        this.m_climber = climb;
        this.m_hopper = hopper;
        this.m_LED = LED;
    }

    public Command driveRequest(DriveStates requestedState, DoubleSupplier xSupplier, DoubleSupplier ySupplier, double maxSpeed){
        updateLED();
        return run(()->{
            this.driveState = requestedState;
            if (driveState == DriveStates.AIMING){
                var params = ShotCalculator.getInstance().getParameters();
                m_drive.DriveWithAngle(xSupplier, ySupplier, params.robotHeadingRadians(), maxSpeed);
            } else if (driveState == DriveStates.SOTF){
                var params = ShotCalculator.getInstance().getParameters();
                m_drive.DriveWithAngle(xSupplier, ySupplier, params.robotHeadingRadians(), maxSpeed*0.5); //50%
            } else{
                //just update state to regular drive
            }
        });
    }

    public Command intakeRequest(IntakeStates requestedState){
        updateLED();
        this.intakeState = requestedState;
        return this.runOnce(() -> m_intake.setState(requestedState));
    }

    public Command hopperRequest(HopperStates requestedState){
        updateLED();
        this.hopperState = requestedState;
        return this.runOnce(() -> m_hopper.setState(requestedState));
    }

    public Command climbRequest(ClimbStates requestedState){
        updateLED();
        this.climbStates = requestedState;
        return runOnce(() -> m_climber.setState(requestedState));
    }

    public Command shooterRequest(ShooterStates requestedState) {
        updateLED();
        // Determine the logical state first  (Home and Idle do nothing to position)
        boolean isActionState = (requestedState == ShooterStates.AIMING || 
                                requestedState == ShooterStates.SHOOTING || 
                                requestedState == ShooterStates.TEST);
        boolean isIntakeSafe = (intakeState != IntakeStates.START_POS && intakeState != IntakeStates.HOME);

        //Assign the final result to a new variable
        final ShooterStates finalState = (isActionState && !isIntakeSafe) 
                                        ? this.shooterState 
                                        : requestedState;

        //Update the class member
        if (this.shooterState == ShooterStates.REZERO){
            if (m_shooter.atState()){
                this.shooterState = finalState;
            }
        } else{
            this.shooterState = finalState;
        } 
        return runOnce(() -> m_shooter.setState(finalState));
    }

    public boolean readyToShoot(){
        if (m_shooter.atState() 
        && m_drive.getRotationalError() < Units.degreesToRadians(5) 
        && m_drive.getTimeSinceLastTagSeen()<0.1){
            return true;
        } else{
            return false;
        }
    }

    public void updateLED(){
        var params = ShotCalculator.getInstance().getParameters();
        if ((this.shooterState == ShooterStates.AIMING || this.shooterState == ShooterStates.SHOOTING) && readyToShoot()){
            if (params.isPassing()){
                runOnce(() -> m_LED.setCandle(kPurple, animation.solid));
            } else{
                runOnce(() -> m_LED.setCandle(kGreen, animation.solid));
            }

        } else if ((this.shooterState == ShooterStates.AIMING || this.shooterState == ShooterStates.SHOOTING)){
            if (params.isPassing()){
                runOnce(() -> m_LED.setCandle(kPurple, animation.strobe));
            } else{
                runOnce(() -> m_LED.setCandle(kGreen, animation.strobe));
            }

        } else if (this.intakeState == IntakeStates.INTAKE_ACTIVE){
            runOnce(() -> m_LED.setCandle(kBlue, animation.strobe));

        } else if (DriverStation.isDisabled()){
            runOnce(() -> m_LED.setCandle(kWhite, animation.rgbFade));

        } else if (DriverStation.isAutonomous()){
            runOnce(() -> m_LED.setCandle(kRed, animation.strobe));

        } else if (DriverStation.isTeleop()){
            runOnce(() -> m_LED.setCandle(kWhite, animation.solid));

        }
    }


}