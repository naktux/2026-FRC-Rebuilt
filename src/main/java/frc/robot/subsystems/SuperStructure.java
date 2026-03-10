package frc.robot.subsystems;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.signals.Animation0TypeValue;
import com.ctre.phoenix6.signals.RGBWColor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Constants;
import frc.robot.subsystems.HoodShooter.ShooterSubsystem;
import frc.robot.subsystems.HoodShooter.ShotCalculator;
import frc.robot.subsystems.SuperStructure.DriveStates;
import frc.robot.subsystems.SuperStructure.HopperStates;
import frc.robot.subsystems.SuperStructure.IntakeRollerState;
import frc.robot.subsystems.SuperStructure.IntakeStates;
import frc.robot.subsystems.SuperStructure.ShooterStates;

public class SuperStructure extends SubsystemBase {
    public static final RGBWColor kGreen = new RGBWColor(0, 217, 0, 0);
    public static final RGBWColor kWhite = new RGBWColor(0, 0, 0, 217);
    public static final RGBWColor kBlue = new RGBWColor(0, 0, 217, 0);
    public static final RGBWColor kRed = new RGBWColor(217, 0, 0, 0);
    public static final RGBWColor kPurple = new RGBWColor(217, 0, 217, 0);

    public enum ShooterStates { HOME, AIMING, SHOOTING, TEST, IDLE, REZERO }
    public enum HopperStates { OFF, FEED }
    public enum IntakeStates { START_POS, HOME, INTAKE_DEPLOYED,INTAKE_TRAVEL, AGITATING}
    public enum IntakeRollerState { INTAKE_ACTIVE, INTAKE_OFF, INTAKE_SLOW}
    public enum DriveStates { FIELD, AIMING, SOTF }
    public enum ClimbStates { HOME, EXTENDED, RETRACTED, REZERO, TEST }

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
        ShotCalculator.getInstance(m_drive);
        updateLED();

    }

    // --- INTERNAL SETTERS (Non-Command) ---

    private void setShooterState(ShooterStates requestedState) {
        boolean isActionState = (requestedState == ShooterStates.AIMING || 
                                requestedState == ShooterStates.SHOOTING || 
                                requestedState == ShooterStates.TEST);
        boolean isIntakeSafe = (m_intake.getIntakeAngle() < 120);

        ShooterStates finalState = (isActionState && !isIntakeSafe) 
                                        ? this.shooterState 
                                        : requestedState;

        if (requestedState == ShooterStates.TEST){
            this.shooterState = ShooterStates.TEST;
        }
        Command stateCommand = m_shooter.setState(finalState);
        stateCommand.schedule();
    }

    private void setHopperState(HopperStates requestedState) {
        this.hopperState = requestedState;
        Command stateCommand = m_hopper.setState(requestedState);

        stateCommand.schedule();
    }

    private void setIntakeState(IntakeStates requestedState) {
        this.intakeState = requestedState;
        
        // Get the command from the method
        Command stateCommand = m_intake.setState(requestedState);
        
        // Schedule it so the robot actually executes the logic
        stateCommand.schedule();
    }

    private void setIntakeRollerState(IntakeRollerState rollerState) {
        this.intaking = (rollerState == IntakeRollerState.INTAKE_ACTIVE);
        Command stateCommand = m_intake.setRollerState(rollerState);
        stateCommand.schedule();
        
    }

    // --- PUBLIC COMMANDS ---

    public Command driveRequest(DriveStates requestedState) {
        return run(() -> {
            this.driveState = requestedState;
            updateLED();
        }).finallyDo((interrupted) -> {
            this.driveState = DriveStates.FIELD;
        });
    }

    public Command intakeRequest(IntakeStates requestedState) {
        this.intakeState = requestedState;
        return run(() -> setIntakeState(requestedState));
    }

    public Command intakeRollerRequest(IntakeRollerState rollerState) {
        return runOnce(() -> setIntakeRollerState(rollerState));
    }


    public Command shooterRequest(ShooterStates requestedState) {
        return run(() -> {
            setShooterState(requestedState);
            updateLED();
        }).finallyDo((interrupted) -> {
            setShooterState(ShooterStates.IDLE);
            updateLED();
        });
    }
    public Command autonShooterRequest(ShooterStates requestedState) {
        return run(() -> {
            setShooterState(requestedState);
            updateLED();
        });
    }

    public Command climbRequest(ClimbStates requestedState) {
        return run(() -> {
            this.climbStates = requestedState;
            m_climber.setState(requestedState).schedule();;
        });
    }

    public Command hopperRequest(HopperStates requestedState) {
    return run(() -> setHopperState(requestedState))
           .finallyDo((interrupted) -> setHopperState(HopperStates.OFF));
    }

    public Command firingCommand(ShooterStates sState, HopperStates hState, DriveStates dState) {
        return runOnce(() -> {
            setShooterState(sState);
            setHopperState(hState);
            this.driveState = dState;
            updateLED();
        })
        .andThen(
            Commands.either(
                Commands.waitSeconds(Constants.intakeConstants.retractDelay)
                    .andThen(runOnce(() -> {
                        setIntakeState(IntakeStates.AGITATING);
                        setIntakeRollerState(IntakeRollerState.INTAKE_SLOW);
                    })),
                Commands.none(),
                () -> this.intakeState == IntakeStates.INTAKE_TRAVEL && sState == ShooterStates.SHOOTING
            )
        )
        .andThen(Commands.idle()) 
        .finallyDo((interrupted) -> {
            setShooterState(ShooterStates.IDLE);
            setHopperState(HopperStates.OFF);
            this.driveState = DriveStates.FIELD;
            if (this.intakeState == IntakeStates.AGITATING){
                setIntakeState(IntakeStates.INTAKE_TRAVEL);
                setIntakeRollerState(IntakeRollerState.INTAKE_OFF);
            }
            updateLED();
        });
    }


    public Command autonFireCommand(ShooterStates sState, HopperStates hState) {
        return run(() -> {
            setShooterState(sState);
            setHopperState(hState);
            updateLED();
            if (this.intakeState == IntakeStates.INTAKE_TRAVEL && sState == ShooterStates.SHOOTING){
                setIntakeState(IntakeStates.AGITATING);
                setIntakeRollerState(IntakeRollerState.INTAKE_SLOW);
            }
        });
    }

    public Command autonEndFireCommand() {
        return run(()->{setShooterState(ShooterStates.IDLE);
            updateLED();
            setHopperState(HopperStates.OFF);
            setIntakeState(IntakeStates.INTAKE_TRAVEL);
            setIntakeRollerState(IntakeRollerState.INTAKE_OFF);
        });
    }

    public Command intaking(IntakeRollerState rollerStateInput) {
        return run(() -> {
            setIntakeRollerState(rollerStateInput);
            if (this.intakeState == IntakeStates.INTAKE_TRAVEL){
                setIntakeState(IntakeStates.INTAKE_DEPLOYED);
            }
            updateLED();
        }).finallyDo((interrupted) -> {
            setIntakeRollerState(IntakeRollerState.INTAKE_OFF);
            if (this.intakeState == IntakeStates.INTAKE_DEPLOYED){
                setIntakeState(IntakeStates.INTAKE_TRAVEL);
            }
            updateLED();
        });
    }

    public Command autonIntake(IntakeRollerState rollerStateInput) {
        return run(() -> {
            setIntakeRollerState(rollerStateInput);
            if (this.intakeState == IntakeStates.INTAKE_TRAVEL){
                setIntakeState(IntakeStates.INTAKE_DEPLOYED);
            }
            updateLED();
        });
    }

    public Command autonEndIntake() {
        return run(() -> {
            setIntakeRollerState(IntakeRollerState.INTAKE_OFF);
            if (this.intakeState == IntakeStates.INTAKE_DEPLOYED){
                setIntakeState(IntakeStates.INTAKE_TRAVEL);
            }
            updateLED();
        });
    }

    // --- HELPERS ---

    public boolean readyToShoot() {
        return m_shooter.atState(1.0,1.0) 
            && m_drive.getRotationalError() < Units.degreesToRadians(5) 
            && m_drive.getTimeSinceLastTagSeen() < 0.1;
    }

    @Override
    public void periodic() {
        updateLED();
    }

    public void updateLED() {
        var params = ShotCalculator.getInstance().getParameters();
        RGBWColor color = kWhite;
        var anim = Animation0TypeValue.Empty;

        if (this.shooterState == ShooterStates.AIMING || this.shooterState == ShooterStates.SHOOTING) {
            color = params.isPassing() ? kPurple : kGreen;
            anim = readyToShoot() ? Animation0TypeValue.Empty : Animation0TypeValue.Strobe;
        } 
        else if (intaking) {
            color = kBlue;
            anim = Animation0TypeValue.Strobe;
        } 
        else if (DriverStation.isDisabled()) {
            color = kWhite;
            anim = Animation0TypeValue.RgbFade;
        } 
        else if (DriverStation.isAutonomous()) {
            color = kRed;
            anim = Animation0TypeValue.Strobe;
        } 
        else if (DriverStation.isTeleop()) {
            color = kWhite;
            anim = Animation0TypeValue.Empty;
        }
        m_LED.setCandle(color, anim);
    }
}