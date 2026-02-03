package frc.robot.subsystems;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.signals.RGBWColor;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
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
        SHOOTING,
        SHOOTING_INTAKE
    }
    
    public enum IntakeRollerState{
        INTAKE_ACTIVE,
        INTAKE_OFF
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
    public boolean intaking;

    public SuperStructure(IntakeSubsystem intake, ShooterSubsystem shooter, CommandSwerveDrivetrain drive, ClimberSubsystem climb, HopperSubsystem hopper, LEDSubsystem LED) {
        this.m_intake = intake;
        this.m_shooter = shooter;
        this.m_drive = drive;
        this.m_climber = climb;
        this.m_hopper = hopper;
        this.m_LED = LED;
        intaking = false;
    }

        public Command driveRequest(DriveStates requestedState, DoubleSupplier xSupplier, DoubleSupplier ySupplier, double maxSpeed) {
            return run(() -> {
                // This runs continuously while the command is active
                this.driveState = requestedState;
                updateLED(); 
                
                var params = ShotCalculator.getInstance().getParameters();
                
                if (driveState == DriveStates.AIMING) {
                    m_drive.DriveWithAngle(xSupplier, ySupplier, params.robotHeadingRadians(), maxSpeed);
                } else if (driveState == DriveStates.SOTF) {
                    m_drive.DriveWithAngle(xSupplier, ySupplier, params.robotHeadingRadians(), maxSpeed * 0.5);
                }
            }).finallyDo((interrupted) -> {

                this.driveState = DriveStates.FIELD;
            });
        }

    public Command intakeRequest(IntakeStates requestedState){
        updateLED();
        this.intakeState = requestedState;
        return this.runOnce(() -> m_intake.setState(requestedState));
    }

    public Command intakeRollerRequest(IntakeRollerState rollerState){
        updateLED();
        if (rollerState == IntakeRollerState.INTAKE_ACTIVE){
            intaking = true;
        } else{
            intaking = false;
        }
        return this.runOnce(() -> m_intake.setRollerState(rollerState));
    }


    public Command hopperRequest(HopperStates requestedState) {
    return run(() -> {
        this.hopperState = requestedState;
        m_hopper.setState(requestedState);
        updateLED();
    })
    .finallyDo((interrupted) -> {
        this.hopperState = HopperStates.OFF; 
        m_hopper.setState(HopperStates.OFF);
        updateLED();
    });
}

    public Command climbRequest(ClimbStates requestedState){
        updateLED();
        this.climbStates = requestedState;
        return runOnce(() -> m_climber.setState(requestedState));
    }

    public Command shooterRequest(ShooterStates requestedState) {
        return run(() -> {
            updateLED();
            boolean isActionState = (requestedState == ShooterStates.AIMING || 
                                    requestedState == ShooterStates.SHOOTING || 
                                    requestedState == ShooterStates.TEST);
            boolean isIntakeSafe = (intakeState != IntakeStates.START_POS && intakeState != IntakeStates.HOME);

            final ShooterStates finalState = (isActionState && !isIntakeSafe) 
                                            ? this.shooterState 
                                            : requestedState;

            if (this.shooterState == ShooterStates.REZERO){
                if (m_shooter.atState()){
                    this.shooterState = finalState;
                }
            } else {
                this.shooterState = finalState;
            } 
            
            m_shooter.setState(this.shooterState);
        })
        .finallyDo((interrupted) -> {
            this.shooterState = ShooterStates.IDLE;
            m_shooter.setState(ShooterStates.IDLE);
            updateLED();
        });
    }

    public Command firingCommand(ShooterStates shooterStateInput, HopperStates hopperStateInput, DriveStates driveStateInput, DoubleSupplier x, DoubleSupplier y, double maxSpeed){
        return new ParallelCommandGroup(
            shooterRequest(shooterStateInput),
            hopperRequest(hopperStateInput),
            driveRequest(driveStateInput, x, y, maxSpeed)
        );
    }

    public Command intaking(IntakeRollerState rollerStateInput, HopperStates hopperStateInput){
        return new ParallelCommandGroup(
            intakeRollerRequest(rollerStateInput),
            hopperRequest(hopperStateInput)
        );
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

        public void updateLED() {
            var params = ShotCalculator.getInstance().getParameters();
            RGBWColor color = kWhite;
            var anim = animation.solid;
            if (this.shooterState == ShooterStates.AIMING || this.shooterState == ShooterStates.SHOOTING) {
                color = params.isPassing() ? kPurple : kGreen;
                anim = readyToShoot() ? animation.solid : animation.strobe;
            } 
            else if (intaking) {
                color = kBlue;
                anim = animation.strobe;
            } 
            else if (DriverStation.isDisabled()) {
                color = kWhite;
                anim = animation.rgbFade;
            } 
            else if (DriverStation.isAutonomous()) {
                color = kRed;
                anim = animation.strobe;
            } 
            else if (DriverStation.isTeleop()) {
                color = kWhite;
                anim = animation.solid;
            }
            m_LED.setCandle(color, anim);
        }


}