package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class ElevatorSubsystem extends SubsystemBase {
    private final TalonFX elevatorMotor;
    private final TalonFXConfiguration config = new TalonFXConfiguration();
    private final MotionMagicVoltage motionMagic = new MotionMagicVoltage(0);

    public ElevatorSubsystem() {
        elevatorMotor = new TalonFX(Constants.ElevatorConstants.kElevatorMotorID);

        config.Slot0.kP = 0.2;
        config.Slot0.kI = 0.0;
        config.Slot0.kD = 0.0;
        config.Slot0.kV = 0.12;
        config.Slot0.kS = 0.25;

        config.MotionMagicCruiseVelocity = 50; // rotations per second
        config.MotionMagicAcceleration = 100;  // rotations per second^2

        elevatorMotor.getConfigurator().apply(config);
        elevatorMotor.setNeutralMode(NeutralModeValue.Brake);
    }

    public void setElevatorPosition(double rotations) {
        
        elevatorMotor.setControl(motionMagic.withPosition(rotations));
    }

    public void setManualDutyCycle(double DutyCycle) {
        elevatorMotor.setControl(new DutyCycleOut(DutyCycle));
    }

    public double getPosition() {
        return elevatorMotor.getPosition().getValueAsDouble();
    }

    public void stop() {
        elevatorMotor.setControl(new DutyCycleOut(0));
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Elevator Position", getPosition());
    }
}
