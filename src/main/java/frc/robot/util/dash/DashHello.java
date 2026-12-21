package frc.robot.util.dash;

import static frc.robot.constant.DashConstants.kCaps;
import static frc.robot.constant.DashConstants.kCoreMajor;
import static frc.robot.constant.DashConstants.kCoreMinor;
import static frc.robot.constant.DashConstants.kGameRev;
import static frc.robot.constant.DashConstants.kSeason;

public final class DashHello {
  private DashHello() {
  }

  public static long[] value(long bootId) {
    return new long[] { kCoreMajor, kCoreMinor, kSeason, kGameRev, bootId, kCaps };
  }

  public static boolean hasCapability(long cap) {
    return (kCaps & cap) != 0;
  }
}
