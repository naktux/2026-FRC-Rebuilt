package frc.robot.subsystems;

import frc.robot.subsystems.HoodShooter.ShooterSubsystem;

public class SuperStructure {

    public enum SuperstructureState {
        HOME,
        INTAKE_DEPLOYED,
        INTAKE_ACTIVE,
        AIMING,
        SHOOTING,
        SHOOTING_INTAKE,
        CLIMB,
        SOTF
    }


    // References to the real subsystems
    private final IntakeSubsystem m_intake;
    private final ShooterSubsystem m_shooter;
    private final ClimberSubsystem m_climber;
    private final CommandSwerveDrivetrain m_drive;

    private SuperstructureState m_currentState = SuperstructureState.HOME;

    public SuperStructure(IntakeSubsystem intake, ShooterSubsystem shooter, CommandSwerveDrivetrain drive, ClimberSubsystem climb) {
        this.m_intake = intake;
        this.m_shooter = shooter;
        this.m_drive = drive;
        this.m_climber = climb;
    }

    public void stateRequest(SuperstructureState requestedState){
        m_currentState = requestedState;
    }
}