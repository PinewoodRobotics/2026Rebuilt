package frc.robot.util.dash;

import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.Consumer;

import frc.robot.util.dash.DashState.Drive;

public class DashCommandHandler {
  public static final long kApplied = 0;
  public static final long kNotAllowed = 1;
  public static final long kBadArguments = 2;
  public static final long kUnknownCommand = 3;
  public static final long kWrongBootId = 4;

  public static final String kAutoSelect = "auto.select";

  private static final long kNoNonce = -1;

  private final long bootId;
  // Every nonce seen this boot, not a high-water mark: each dashboard launch starts at a random
  // nonce and two dashboards may run at once, so nonces from different senders do not increase.
  private final Set<Long> seenNonces = new HashSet<>();

  public DashCommandHandler(long bootId) {
    this.bootId = bootId;
  }

  public long[] handle(String[] cmd, Drive drive, List<String> autoOptions, Consumer<String> selectAuto) {
    long nonce = cmd.length > 1 ? parseOr(cmd[1], kNoNonce) : kNoNonce;
    if (cmd.length < 3 || nonce == kNoNonce) {
      return new long[] { nonce, kBadArguments };
    }
    if (parseOr(cmd[0], kNoNonce) != bootId) {
      return new long[] { nonce, kWrongBootId };
    }
    if (!seenNonces.add(nonce)) {
      return new long[] { nonce, kNotAllowed };
    }
    if (!cmd[2].equals(kAutoSelect)) {
      return new long[] { nonce, kUnknownCommand };
    }
    if (cmd.length != 4 || !(cmd[3].isEmpty() || autoOptions.contains(cmd[3]))) {
      return new long[] { nonce, kBadArguments };
    }
    if (drive != Drive.PARKED) {
      return new long[] { nonce, kNotAllowed };
    }

    selectAuto.accept(cmd[3]);
    return new long[] { nonce, kApplied };
  }

  private static long parseOr(String text, long fallback) {
    try {
      return Long.parseLong(text);
    } catch (NumberFormatException e) {
      return fallback;
    }
  }
}
