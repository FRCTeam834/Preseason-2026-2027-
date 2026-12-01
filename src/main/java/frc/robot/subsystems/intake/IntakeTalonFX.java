package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.subsystems.IntakeConstants.RollerState;
import frc.robot.subsystems.IntakeConstants.PivotState;

public class IntakeTalonFX extends SubsystemBase {

    // Motors
    private final TalonFX rollerMotor;
    private final TalonFX pivotMotor;

    // Motor configurations
    private final TalonFXConfiguration rollerConfig =
        new TalonFXConfiguration();

    private final TalonFXConfiguration pivotConfig =
        new TalonFXConfiguration();

    // Control requests
    private final VoltageOut rollerVoltage = new VoltageOut(0);
    private final VoltageOut pivotVoltage = new VoltageOut(0);

    private final MotionMagicVoltage pivotMotionMagic =
        new MotionMagicVoltage(0);

    // States
    private RollerState rollerState;
    private PivotState pivotState;

    private boolean pivotZeroed = false;

    public IntakeTalonFX() {

        rollerMotor = new TalonFX(3);
        pivotMotor = new TalonFX(4);

        // Roller configuration
        rollerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        rollerConfig.CurrentLimits.SupplyCurrentLimit = 40;
        rollerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

        rollerConfig.CurrentLimits.StatorCurrentLimit = 60;
        rollerConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        // Pivot configuration
        pivotConfig.MotorOutput.NeutralMode =
            NeutralModeValue.Brake;

        pivotConfig.CurrentLimits.SupplyCurrentLimit = 30;
        pivotConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

        pivotConfig.CurrentLimits.StatorCurrentLimit = 40;
        pivotConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        // Pivot gear ratio
        pivotConfig.Feedback.SensorToMechanismRatio = 25.0;

        // PID gains
        pivotConfig.Slot0.kP = 10.0;
        pivotConfig.Slot0.kI = 0.0;
        pivotConfig.Slot0.kD = 0.0;

        // Feedforward gains
        pivotConfig.Slot0.kS = 0.0;
        pivotConfig.Slot0.kV = 0.0;
        pivotConfig.Slot0.kA = 0.0;

        // Motion Magic constraints
        pivotConfig.MotionMagic.MotionMagicCruiseVelocity = 0.5;
        pivotConfig.MotionMagic.MotionMagicAcceleration = 1.0;

        // Pivot software limits
        pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
            Units.radiansToRotations(2.15);

        pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 0.0;

        // Apply configurations
        rollerMotor.getConfigurator().apply(rollerConfig);
        pivotMotor.getConfigurator().apply(pivotConfig);

        // Initial states
        rollerState = RollerState.STOP;
        pivotState = PivotState.STOW;

        rollerMotor.stopMotor();
        pivotMotor.stopMotor();
    }

    // Roller stuff

    public void setDesiredRollerState(RollerState state) {
        rollerState = state;
    }

    public RollerState getRollerState() {
        return rollerState;
    }

    public void setRollerVoltage(double voltage) {
        rollerMotor.setControl(
            rollerVoltage.withOutput(
                MathUtil.clamp(voltage, -12.0, 12.0)
            )
        );
    }

    public void stopRollers() {
        rollerState = RollerState.STOP;
        rollerMotor.stopMotor();
    }

    public double getRollerVelocity() {
        return Units.rotationsToRadians(
            rollerMotor.getVelocity().getValueAsDouble()
        );
    }

    public double getRollerPosition() {
        return Units.rotationsToRadians(
            rollerMotor.getPosition().getValueAsDouble()
        );
    }

    public double getRollerVoltage() {
        return rollerMotor.getMotorVoltage().getValueAsDouble();
    }

    // Pivot Stuff

    public void setDesiredPivotState(PivotState state) {
        pivotState = state;
    }

    public PivotState getPivotState() {
        return pivotState;
    }

    public void setPivotPosition(double positionRad) {
        if (!pivotZeroed) {
            return;
        }
        pivotMotor.setControl(
            pivotMotionMagic.withPosition(
                Units.radiansToRotations(positionRad)
            )
        );
    }

    public void setPivotVoltage(double voltage) {
        pivotMotor.setControl(
            pivotVoltage.withOutput(
                MathUtil.clamp(voltage, -12.0, 12.0)
            )
        );
    }

    public void stopPivot() {
        pivotState = PivotState.OFF;
        pivotMotor.stopMotor();
    }

    public double getPivotPosition() {
        return Units.rotationsToRadians(
            pivotMotor.getPosition().getValueAsDouble()
        );
    }

    public double getPivotVelocity() {
        return Units.rotationsToRadians(
            pivotMotor.getVelocity().getValueAsDouble()
        );
    }

    public double getPivotVoltage() {
        return pivotMotor.getMotorVoltage().getValueAsDouble();
    }

    public boolean atPivotSetpoint() {
        return pivotZeroed && MathUtil.isNear(
            pivotState.positionRad,
            getPivotPosition(),
            Units.degreesToRadians(2.0)
        );
    }

    public void zeroPivotPosition() {
        pivotZeroed = pivotMotor.setPosition(0).isOK();
    }

    public boolean isPivotZeroed() {
        return pivotZeroed;
    }


    @Override
    public void periodic() {
        // Roller control
        setRollerVoltage(rollerState.voltage);

        // Prevent pivot movement before zeroing
        if (!pivotZeroed) {
            pivotMotor.stopMotor();
            return;
        }

        // Pivot state control
        switch (pivotState) {

            case STOW -> {
              setPivotPosition(PivotState.STOW.positionRad);
            }
              
            case UP -> {
                setPivotPosition(PivotState.UP.positionRad);
            }

            case DEPLOYING -> {
                setPivotPosition(PivotState.DEPLOYING.positionRad);
            }

            case DEPLOYED -> {
                setPivotVoltage(-0.1);
            }

            case OFF -> {
                pivotMotor.stopMotor();
            } 
        }

        // Automatic pivot state transition
        if (pivotState == PivotState.DEPLOYING && atPivotSetpoint()) {
            pivotState = PivotState.DEPLOYED;
        }
    }
}


