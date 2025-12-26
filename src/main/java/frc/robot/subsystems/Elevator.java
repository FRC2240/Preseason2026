package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.utils.MathUtils;
import edu.wpi.first.math.util.Units;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecond;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.signals.GravityTypeValue;

public class Elevator extends SubsystemBase {
    public TalonFX leftMotor = new TalonFX(Constants.Elevator.LEFT_MOTOR_ID);
    public TalonFX rightMotor = new TalonFX(Constants.Elevator.RIGHT_MOTOR_ID);

    MotionMagicTorqueCurrentFOC req = new MotionMagicTorqueCurrentFOC(0);

    // Elevator Sim
    private static final double kGearRatio = 20.0;
    // private final DCMotorSim m_motorSimModel = new DCMotorSim(
    // LinearSystemId.createElevatorSystem(DCMotor.getKrakenX60Foc(2), 2.0, 0.05,
    // kGearRatio),
    // DCMotor.getKrakenX60Foc(2), 0.01, 0.01
    // );

    private final ElevatorSim m_elevatorSim = new ElevatorSim(
            DCMotor.getKrakenX60Foc(2),
            kGearRatio,
            4.0,
            Units.inchesToMeters(2.0),
            0.0,
            1.0,
            true,
            0,
            0.01,
            0.0);

    public Elevator() {
        TalonFXConfiguration conf = new TalonFXConfiguration();
        conf.MotionMagic.MotionMagicAcceleration = 250;
        conf.MotionMagic.MotionMagicCruiseVelocity = 35;

        conf.Slot0.kP = 40;
        conf.Slot0.kS = 4.5;
        conf.Slot0.kD = 10;

        conf.Slot0.GravityType = GravityTypeValue.Elevator_Static;

        leftMotor.getConfigurator().apply(conf);

        rightMotor.setControl(new Follower(leftMotor.getDeviceID(), true));
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Elevator/position", leftMotor.getPosition().getValueAsDouble());
    }

    public Angle getPosition() {
        return leftMotor.getPosition().getValue();
    }

    public void setPosition(Angle position) {
        MathUtils.clamp(position, Constants.Elevator.MIN_POSITION, Constants.Elevator.MAX_POSITION);
        leftMotor.setControl(req.withPosition(position));
    }

    public Command setPositionCommand(Angle position) {
        return Commands.run(() -> {
            setPosition(position);
        }, this)
                .withName("Set Elevator Position")
                .until(() -> {
                    return getPosition().isNear(position, Constants.Elevator.POSITION_THRESHOLD);
                });
    }

    public Command elevatorOffsetsCommand(Angle amount) {
        return Commands.runOnce(() -> {
            setPosition(getPosition().plus(amount));
        });
    };

    private Angle metersToRotations(Distance meters) {
        /* Divide the distance by the wheel radius to get radians */
        Distance rad = Inches.of(2.0);
        var wheelRadians = meters.in(Meters) / rad.in(Meters);
        /* Then multiply by gear ratio to get rotor rotations */
        return Radians.of(wheelRadians * this.kGearRatio);
    }

    private AngularVelocity linearToAngularVelocity(LinearVelocity meters) {
        /* Divide the distance by the wheel radius to get radians */
        Distance rad = Inches.of(2.0);

        var wheelRadians = meters.in(MetersPerSecond) / rad.in(Meters);
        /* Then multiply by gear ratio to get rotor rotations */
        return RadiansPerSecond.of(wheelRadians * this.kGearRatio);
    }

    @Override
    public void simulationPeriodic() {
        var leftSim = leftMotor.getSimState();
        leftSim.setSupplyVoltage(RobotController.getBatteryVoltage());

        m_elevatorSim.update(0.020); // assume 20 ms loop time
        m_elevatorSim.setInput(leftSim.getMotorVoltage());

        var leftPos = metersToRotations(Meters.of(m_elevatorSim.getPositionMeters()));
        var leftVel = linearToAngularVelocity(MetersPerSecond.of(m_elevatorSim.getVelocityMetersPerSecond()));

        leftSim.setRawRotorPosition(leftPos);
        leftSim.setRotorVelocity(leftVel);
    }
}
