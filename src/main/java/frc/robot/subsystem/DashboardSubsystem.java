package frc.robot.subsystem;

import static frc.robot.constant.DashConstants.*;

import java.util.List;
import java.util.concurrent.ThreadLocalRandom;

import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.util.PathPlannerLogging;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.IntegerArrayPublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StringArrayPublisher;
import org.wpilib.networktables.StringArraySubscriber;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.system.Timer;

import frc.robot.subsystem.GlobalPosition.GMFrame;
import frc.robot.util.dash.AutoPathSampler;
import frc.robot.util.dash.DashClock;
import frc.robot.util.dash.DashCommandHandler;
import frc.robot.util.dash.DashMotion;
import frc.robot.util.dash.DashPathPoint;
import frc.robot.util.dash.DashState;
import frc.robot.util.dash.DashState.AllianceColor;
import frc.robot.util.dash.DashState.Drive;

public class DashboardSubsystem extends SubsystemBase {
  private static DashboardSubsystem self;

  private final NetworkTableInstance nt = NetworkTableInstance.getDefault();
  private final DriveStateCalculator calculator = new DriveStateCalculator();
  private final DashCommandHandler commandHandler;
  private final AutoPathSampler autoPath = new AutoPathSampler();

  private final IntegerArrayPublisher helloPublisher;
  private final StructPublisher<DashState> statePublisher;
  private final StructPublisher<DashClock> clockPublisher;
  private final StructPublisher<DashMotion> motionPublisher;
  private final StringArrayPublisher autoOptionsPublisher;
  private final StringPublisher autoSelectedPublisher;
  private final IntegerArrayPublisher ackPublisher;
  private final StringArraySubscriber cmdSubscriber;
  private StructArrayPublisher<DashPathPoint> pathPublisher;

  private Drive drive;
  private long loop;
  private boolean publishPathNextLoop;
  private boolean reportedError;

  public static DashboardSubsystem GetInstance() {
    if (self == null) {
      self = new DashboardSubsystem();
    }

    return self;
  }

  private DashboardSubsystem() {
    long bootId = ThreadLocalRandom.current().nextInt() & 0x7fffffffL;
    commandHandler = new DashCommandHandler(bootId);

    helloPublisher = nt.getIntegerArrayTopic(kHelloTopic).publish();
    helloPublisher.set(new long[] { kCoreMajor, kCoreMinor, kSeason, kGameRev, bootId });

    statePublisher = nt.getStructTopic(kStateTopic, DashState.struct).publish();
    clockPublisher = nt.getStructTopic(kClockTopic, DashClock.struct).publish();
    motionPublisher = nt.getStructTopic(kMotionTopic, DashMotion.struct).publish(PubSubOption.KEEP_DUPLICATES);

    autoOptionsPublisher = nt.getStringArrayTopic(kAutoOptionsTopic).publish();
    autoOptionsPublisher.set(PathPlannerSubsystem.GetInstance().getAutoNames().toArray(new String[0]));
    autoSelectedPublisher = nt.getStringTopic(kAutoSelectedTopic).publish();

    ackPublisher = nt.getIntegerArrayTopic(kAckTopic).publish(PubSubOption.KEEP_DUPLICATES);
    cmdSubscriber = nt.getStringArrayTopic(kCmdTopic)
        .subscribe(new String[0], PubSubOption.SEND_ALL, PubSubOption.pollStorage(kRememberedNonces));

    PathPlannerLogging.setLogActivePathCallback(poses -> guarded(() -> onActivePath(poses)));
  }

  @Override
  public void periodic() {
    guarded(this::publish);
  }

  private void guarded(Runnable action) {
    try {
      action.run();
    } catch (RuntimeException e) {
      if (!reportedError) {
        reportedError = true;
        DriverStationErrors.reportError("Dashboard publishing failed: " + e, e.getStackTrace());
      }
    }
  }

  private void publish() {
    double now = Timer.getTimestamp();
    loop++;

    var out = calculator.update(new DriveStateCalculator.Inputs(
        now,
        RobotState.isDSAttached(),
        RobotState.isEnabled(),
        RobotState.getRobotMode(),
        RobotState.isEStopped(),
        MatchState.getMatchTime(),
        false));
    out.drive().ifPresent(d -> {
      drive = d;
      statePublisher.set(new DashState(d, allianceColor()));
    });
    clockPublisher.set(out.clock());

    publishMotion();
    handleCommands();
    autoSelectedPublisher.set(PathPlannerSubsystem.GetInstance().getSelectedAutoName());
    publishAutoPath(now);

    Logger.recordOutput("Dashboard/Drive", drive == null ? "" : drive.name());
  }

  private static AllianceColor allianceColor() {
    return MatchState.getAlliance()
        .map(a -> a == Alliance.RED ? AllianceColor.RED : AllianceColor.BLUE)
        .orElse(AllianceColor.UNKNOWN);
  }

  private void publishMotion() {
    Pose2d pose = GlobalPosition.Get();
    ChassisVelocities v = GlobalPosition.Velocity(GMFrame.kFieldRelative);
    boolean moving = Math.hypot(v.vx, v.vy) > kMovingSpeedThreshold || Math.abs(v.omega) > kMovingSpeedThreshold;
    if (!RobotState.isEnabled() && !moving && loop % kIdleMotionLoops != 0) {
      return;
    }

    DashMotion motion = new DashMotion(
        (float) pose.getX(), (float) pose.getY(), (float) pose.getRotation().getRadians(),
        (float) v.vx, (float) v.vy, (float) v.omega,
        GlobalPosition.isValid());
    boolean finite = Float.isFinite(motion.x()) && Float.isFinite(motion.y()) && Float.isFinite(motion.heading())
        && Float.isFinite(motion.vx()) && Float.isFinite(motion.vy()) && Float.isFinite(motion.omega());
    motionPublisher.set(finite ? motion : new DashMotion(0, 0, 0, 0, 0, 0, false));
  }

  private void handleCommands() {
    PathPlannerSubsystem pathPlanner = PathPlannerSubsystem.GetInstance();
    for (String[] cmd : cmdSubscriber.readQueueValues()) {
      ackPublisher.set(commandHandler.handle(cmd, drive, pathPlanner.getAutoNames(), pathPlanner::selectAuto));
    }
  }

  private void onActivePath(List<Pose2d> poses) {
    if (poses.isEmpty()) {
      autoPath.stop();
      publishPath(new DashPathPoint[0]);
      return;
    }

    PathPlannerSubsystem.GetInstance().getTrajectoryForPath(PathPlannerAuto.currentPathName)
        .ifPresentOrElse(trajectory -> autoPath.start(trajectory, Timer.getTimestamp()), autoPath::stop);
    publishPathNextLoop = true;
  }

  private void publishAutoPath(double now) {
    if (autoPath.isActive() && drive != Drive.AUTO) {
      autoPath.stop();
      publishPath(new DashPathPoint[0]);
    }
    if (publishPathNextLoop || (autoPath.isActive() && loop % kPathLoops == 0)) {
      publishPathNextLoop = false;
      publishPath(autoPath.sample(now));
    }
  }

  private void publishPath(DashPathPoint[] points) {
    // The dashboard reads an announced /dash/path as "this robot has a planner", so wait for a real path.
    if (pathPublisher == null) {
      if (points.length == 0) {
        return;
      }
      pathPublisher = nt.getStructArrayTopic(kPathTopic, DashPathPoint.struct).publish();
    }
    pathPublisher.set(points);
  }
}
