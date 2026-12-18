package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Radians;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;


public class ArmIOSparkMax  implements ArmIO {
    private SparkMax armMotor;
    private SparkMaxConfig motorConfig;
    private ProfiledPIDController pidController;
    private RelativeEncoder encoder;
    //private SparkClosedLoopController controller;
    private ArmFeedforward feedforward = new ArmFeedforward(ArmConstants.kS, ArmConstants.kG, ArmConstants.kV, ArmConstants.kA);

    private double setpoint = 0.0;
    private double appliedVoltage = 0.0;
    private boolean isVoltageMode = true;

    public ArmIOSparkMax() {
        this.armMotor = new SparkMax(ArmConstants.armMotorID, com.revrobotics.spark.SparkLowLevel.MotorType.kBrushless);
        this.motorConfig = new SparkMaxConfig();

        motorConfig.idleMode(IdleMode.kBrake).inverted(ArmConstants.isInverted).voltageCompensation(12.0).smartCurrentLimit(ArmConstants.maxStator);
        
        motorConfig.encoder.positionConversionFactor(Math.PI * 2 / ArmConstants.gearing).velocityConversionFactor(Math.PI * 2 / (ArmConstants.gearing * 60));

        this.pidController = new ProfiledPIDController(ArmConstants.kP, ArmConstants.kI, ArmConstants.kD, new TrapezoidProfile.Constraints(ArmConstants.maxVelocity, ArmConstants.maxAcceleration));
        pidController.enableContinuousInput(-Math.PI, Math.PI);

        //motorConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        //motorConfig.closedLoop.pid(ArmConstants.kP, ArmConstants.kI, ArmConstants.kD, ClosedLoopSlot.kSlot0);

        armMotor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        //this.controller = armMotor.getClosedLoopController();

        this.encoder = armMotor.getEncoder();

        encoder.setPosition(Math.PI / 2);

    }

    @Override
    public void updateInputs(ArmInputs inputs) {

        if (!isVoltageMode) {
            appliedVoltage = pidController.calculate(encoder.getPosition(), setpoint) + feedforward.calculate(encoder.getPosition(), encoder.getVelocity());
        }
        
        armMotor.setVoltage(MathUtil.clamp(appliedVoltage, ArmConstants.minVoltage, ArmConstants.maxVoltage));

        inputs.armAngle = Radians.of(encoder.getPosition());
        inputs.armVelocity = encoder.getVelocity();
        inputs.motorStatorCurrent = armMotor.getAppliedOutput();
        inputs.motorVoltage = armMotor.getBusVoltage();
        //inputs.armSetpoint = controller.getSetpoint();
        inputs.armSetpoint = setpoint;
        inputs.temperature = armMotor.getMotorTemperature();
    }

    @Override
    public void setPosition(double setpointRads) {
        if (isVoltageMode) {
            pidController.reset(encoder.getPosition(), encoder.getVelocity());
        }
        isVoltageMode = false;
        this.setpoint = MathUtil.clamp(setpointRads, ArmConstants.minAngle, ArmConstants.maxAngle);
        //controller.setSetpoint((this.setpoint), ControlType.kPosition, ClosedLoopSlot.kSlot0, feedforward.calculate(encoder.getPosition(), encoder.getVelocity()), ArbFFUnits.kVoltage);
        pidController.setGoal(setpoint);
    }

    @Override
    public void setVoltage(double volts) {
        isVoltageMode = true;
        appliedVoltage = volts;
    }

    @Override
    public void stop() {
        isVoltageMode = true;
        appliedVoltage = 0.0;
    }


    
}