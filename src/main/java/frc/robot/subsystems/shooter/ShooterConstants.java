package frc.robot.subsystems;

public class ShooterConstants {
    public static enum ShooterState {
        STOPPED,
        IDLE,
        ACTIVE
    }

    public static final double idleRPM = 1000;
    public static final double activeRPM = 3000;
    public static final double toleranceRPM = 100;
}
