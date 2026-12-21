package frc.robot.constant;

public class DashConstants {
  public static final long kCoreMajor = 1;
  public static final long kCoreMinor = 0;
  public static final long kSeason = 2027;
  public static final long kGameRev = 0;

  public static final long kCapFsd = 1;
  public static final long kCaps = 0;

  public static final String kHelloTopic = "/dash/hello";
  public static final String kStateTopic = "/dash/state";
  public static final String kClockTopic = "/dash/clock";
  public static final String kMotionTopic = "/dash/motion";
  public static final String kPathTopic = "/dash/path";
  public static final String kAutoOptionsTopic = "/dash/auto/options";
  public static final String kAutoSelectedTopic = "/dash/auto/selected";
  public static final String kCmdTopic = "/dash/cmd";
  public static final String kAckTopic = "/dash/ack";

  public static final double kEndWindowS = 2.0;
  public static final double kHoldMatchS = 30.0;
  public static final double kHoldPracticeS = 5.0;
  public static final double kGapGraceS = 5.0;
  public static final double kFaultMaxS = 180.0;
  public static final double kStartupWaitS = 2.0;
  public static final double kClockRunningGraceS = 1.2;

  public static final double kMovingSpeedThreshold = 0.05;
  public static final int kIdleMotionLoops = 10;

  public static final int kPathLoops = 5;
  public static final double kPathStepS = 0.2;
  public static final int kPathMaxPoints = 16;

  public static final int kRememberedNonces = 16;
}
