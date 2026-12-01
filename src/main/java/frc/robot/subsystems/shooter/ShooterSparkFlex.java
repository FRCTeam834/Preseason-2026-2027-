package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.subsystems.ShooterConstants.ShooterState;

public class ShooterSparkFlex extends SubsystemBase {

    private final SparkFlex shooterMotorController;
    private final SparkClosedLoopController shooterPIDController;
    private final RelativeEncoder shooterEncoder;
    private final SparkFlexConfig shooterConfig = new SparkFlexConfig();

    private ShooterState shooterState;

    public ShooterSparkFlex() {

        shooterMotorController = new SparkFlex(2, MotorType.kBrushless);

        shooterPIDController = shooterMotorController.getClosedLoopController();
        shooterEncoder = shooterMotorController.getEncoder();

        shooterConfig
            .idleMode(IdleMode.kCoast)
            .voltageCompensation(12.0)
            .smartCurrentLimit(40);

        shooterConfig.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .pid(0.0001, 0, 0)
            .outputRange(-1, 1)
            .positionWrappingEnabled(false);

        shooterConfig.closedLoop.feedForward
            .kV(12.0 / 5700.0);

        shooterMotorController.configure(
            shooterConfig,
            ResetMode.kResetSafeParameters,
            PersistMode.kNoPersistParameters
        );

        shooterState = ShooterState.STOP;
        shooterMotorController.stopMotor();
    }

    public void setDesiredShooterState(ShooterState state) {
        shooterState = state;
    }

    public ShooterState getShooterState() {
        return shooterState;
    }

    public double getFlywheelVelocity() {
        return shooterEncoder.getVelocity();
    }

    public void setDesiredFlywheelSpeed(double speed) {
        shooterPIDController.setSetpoint(
            speed,
            ControlType.kVelocity,
            ClosedLoopSlot.kSlot0
        );
    }

    public void stopShooter() {
        shooterState = ShooterState.STOP;
        shooterMotorController.stopMotor();
    }

    public boolean shooterAtSetpoint() {
        double tolerance = ShooterConstants.SHOOTER_TOLERANCE_RPM;

        return Math.abs(getFlywheelVelocity() - shooterState.rpm) <= tolerance;
    }

    public boolean isShooterIdle() {
        return shooterState == ShooterState.IDLE && shooterAtSetpoint();
    }

    @Override
    public void periodic() {

        switch (shooterState) {
            case IDLE -> setDesiredFlywheelSpeed(ShooterState.IDLE.rpm);
            case SHOOT -> setDesiredFlywheelSpeed(ShooterState.SHOOT.rpm);
            case STOP -> shooterMotorController.stopMotor();
        }
    }
}
