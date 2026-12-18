package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Radians;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;


public class ArmIOSparkMax  implements ArmIO {
    private SparkMax armMotor;
    private SparkMaxConfig motorConfig;
    RelativeEncoder encoder;
    private SparkClosedLoopController controller;
    private ArmFeedforward feedforward = new ArmFeedforward(0.0, ArmConstants.kG, 0.0, 0.0);

    private double setpoint = 0.0;
    private double appliedvoltage = 0.0;
    private boolean isVoltageMode = false;

    public ArmIOSparkMax() {
        this.armMotor = new SparkMax(ArmConstants.armMotorID, com.revrobotics.spark.SparkLowLevel.MotorType.kBrushless);
        this.motorConfig = new SparkMaxConfig();

        motorConfig.idleMode(IdleMode.kBrake).inverted(false).voltageCompensation(12.0).smartCurrentLimit(95);
        
        motorConfig.encoder.positionConversionFactor(Math.PI * 2 / ArmConstants.gearing).velocityConversionFactor(Math.PI * 2 / ArmConstants.gearing);

        motorConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        motorConfig.closedLoop.pid(0.8, 0.0, 0.001);

        armMotor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        this.controller = armMotor.getClosedLoopController();

        this.encoder = armMotor.getEncoder();

        encoder.setPosition(0.0);

    }

    @Override
    public void updateInputs(ArmInputs inputs) {
        
        inputs.armAngle = Radians.of(encoder.getPosition());
        inputs.armAngleRads = encoder.getPosition();
        inputs.armVelocity = encoder.getVelocity();
        inputs.motorSupplyCurrent = armMotor.getAppliedOutput();
        inputs.motorVoltage = armMotor.getBusVoltage();
        inputs.armSetpoint = controller.getSetpoint();
        inputs.temperature = armMotor.getMotorTemperature();
    }

    @Override
    public void setPosition(double setpointRads) {
        this.setpoint = MathUtil.clamp(setpointRads, ArmConstants.minAngle, ArmConstants.maxAngle);
        controller.setSetpoint((this.setpoint), ControlType.kPosition, ClosedLoopSlot.kSlot0, feedforward.calculate(encoder.getPosition(), encoder.getVelocity()), ArbFFUnits.kVoltage);
    }

    @Override
    public void setVoltage(double volts) {
        armMotor.setVoltage(MathUtil.clamp(volts, ArmConstants.minVoltage, ArmConstants.maxVoltage));
    }


    
}