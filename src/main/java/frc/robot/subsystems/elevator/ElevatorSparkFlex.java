package frc.robot.subsystems.elevator;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.REVLibError;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.subsystems.elevator.ElevatorConstants.ElevatorState;

public class Elevator extends SubsystemBase {

    // Motors
    private final SparkFlex elevatorMotor1;
    private final SparkFlex elevatorMotor2;

    // Encoder and closed-loop controller
    private final RelativeEncoder relativeEncoder;
    private final SparkClosedLoopController elevatorController;

    // State
    private ElevatorState elevatorState;

    private double manualHeight = 0.0;
    private boolean isZeroed = false;

    public Elevator() {

        elevatorMotor1 = new SparkFlex(10, MotorType.kBrushless);
        elevatorMotor2 = new SparkFlex(11, MotorType.kBrushless);

        relativeEncoder = elevatorMotor1.getEncoder();
        elevatorController = elevatorMotor1.getClosedLoopController();

        // Leader configuration
        SparkFlexConfig leaderConfig = new SparkFlexConfig();

        leaderConfig
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(40)
            .voltageCompensation(12.0)
            .inverted(true);

        // Encoder conversion factors
        leaderConfig.encoder
            .positionConversionFactor(
                2.0 * Math.PI * Units.inchesToMeters(1.75) / 5.0
            )
            .velocityConversionFactor(
                2.0 * Math.PI * Units.inchesToMeters(1.75) / 5.0 / 60.0
            );

        // PID configuration
        leaderConfig.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .pid(0.83, 0.0, 0.0)
            .outputRange(-1.0, 1.0);

        // Feedforward configuration
        leaderConfig.closedLoop.feedForward
            .kS(0.584)
            .kG(0.366)
            .kV(2.15)
            .kA(0.05);

        // MAXMotion configuration
        leaderConfig.closedLoop.maxMotion
            .cruiseVelocity(0.75)
            .maxAcceleration(1.0)
            .allowedProfileError(0.01);

        // Follower configuration
        SparkFlexConfig followerConfig = new SparkFlexConfig();

        followerConfig
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(40)
            .voltageCompensation(12.0)
            .follow(elevatorMotor1, true);

        // Apply configurations
        elevatorMotor1.configure(
            leaderConfig,
            ResetMode.kResetSafeParameters,
            PersistMode.kNoPersistParameters
        );

        elevatorMotor2.configure(
            followerConfig,
            ResetMode.kResetSafeParameters,
            PersistMode.kNoPersistParameters
        );

        // Initial state
        elevatorState = ElevatorState.STOPPED;

        elevatorMotor1.stopMotor();
    }

    // State control

    public void setDesiredState(ElevatorState state) {
        elevatorState = state;
    }

    public ElevatorState getState() {
        return elevatorState;
    }

      // Position Control

    private void moveToHeight(double heightMeters) {

        if (!isZeroed) {
            elevatorMotor1.stopMotor();
            return;
        }

        elevatorController.setSetpoint(
            MathUtil.clamp(
                heightMeters,
                ElevatorConstants.minHeight,
                ElevatorConstants.maxHeight
            ),
            ControlType.kMAXMotionPositionControl,
            ClosedLoopSlot.kSlot0
        );
    }

    public void setDesiredHeight(double heightMeters) {

        manualHeight = MathUtil.clamp(
            heightMeters,
            ElevatorConstants.minHeight,
            ElevatorConstants.maxHeight
        );

        elevatorState = ElevatorState.MANUAL_POSITION;
    }

    // Manual control

    public void setElevatorSpeed(double speed) {
        elevatorState = ElevatorState.MANUAL_OUTPUT;

        elevatorMotor1.set(
            MathUtil.clamp(speed, -1.0, 1.0)
        );
    }

    public void setElevatorVoltage(double voltage) {
        elevatorState = ElevatorState.MANUAL_OUTPUT;

        elevatorMotor1.setVoltage(
            MathUtil.clamp(voltage, -12.0, 12.0)
        );
    }

    public void stop() {
        elevatorState = ElevatorState.STOPPED;
        elevatorMotor1.stopMotor();
    }

    // Getters

    public double getElevatorHeight() {
        return relativeEncoder.getPosition();
    }

    public double getElevatorVelocity() {
        return relativeEncoder.getVelocity();
    }

    public double getElevatorVoltage() {
        return elevatorMotor1.getAppliedOutput()
            * elevatorMotor1.getBusVoltage();
    }

    public double getSetpointHeight() {

        return switch (elevatorState) {

            case STOW, LOW, MID, HIGH ->
                MathUtil.clamp(
                    elevatorState.heightMeters,
                    ElevatorConstants.minHeight,
                    ElevatorConstants.maxHeight
                );

            case MANUAL_POSITION -> manualHeight;

            case STOPPED, MANUAL_OUTPUT -> Double.NaN;
        };
    }

    public boolean isAtSetpoint() {

        return isZeroed
            && elevatorState != ElevatorState.STOPPED
            && elevatorState != ElevatorState.MANUAL_OUTPUT
            && MathUtil.isNear(
                getSetpointHeight(),
                getElevatorHeight(),
                ElevatorConstants.toleranceMeters
            );
    }

    // Zeroing

    public void zeroEncoder() {

        stop();

        isZeroed =
            relativeEncoder.setPosition(0.0) == REVLibError.kOk;

        manualHeight = 0.0;
    }

    public boolean isZeroed() {
        return isZeroed;
    }

    // Periodic

    @Override
    public void periodic() {

        switch (elevatorState) {

            case STOW -> moveToHeight(ElevatorState.STOW.heightMeters);

            case LOW -> moveToHeight(ElevatorState.LOW.heightMeters);

            case MID -> moveToHeight(ElevatorState.MID.heightMeters);

            case HIGH -> moveToHeight(ElevatorState.HIGH.heightMeters);

            case MANUAL_POSITION -> moveToHeight(manualHeight);

            case MANUAL_OUTPUT -> {}
            
            case STOPPED -> elevatorMotor1.stopMotor();
        }
    }
}


