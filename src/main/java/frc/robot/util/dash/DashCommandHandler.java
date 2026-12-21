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
  public static final long kMalformed = 5;

  public static final String kAutoSelect = "auto.select";

  private static final long kNoNonce = -1;
  private static final long kMaxNonce = Integer.MAX_VALUE;

  private final long bootId;
  // Every nonce seen this boot, not a high-water mark: each dashboard launch starts at a random
  // nonce and two dashboards may run at once, so nonces from different senders do not increase.
  private final Set<Long> seenNonces = new HashSet<>();

  public DashCommandHandler(long bootId) {
    this.bootId = bootId;
  }

  public long[] handle(String[] cmd, Drive drive, List<String> autoOptions, Consumer<String> selectAuto) {
    long nonce = cmd.length > 1 ? parseNonce(cmd[1]) : kNoNonce;
    Long cmdBootId = cmd.length > 0 ? parse(cmd[0]) : null;
    if (cmd.length < 3 || nonce == kNoNonce || cmdBootId == null) {
      return new long[] { nonce, kMalformed };
    }
    if (cmdBootId != bootId) {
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

  private static long parseNonce(String text) {
    Long nonce = parse(text);
    return nonce != null && nonce >= 1 && nonce <= kMaxNonce ? nonce : kNoNonce;
  }

  // Long.parseLong also accepts '+' and non-ASCII Unicode digits, which the contract rules out.
  private static Long parse(String text) {
    int start = text.startsWith("-") ? 1 : 0;
    if (text.length() == start) {
      return null;
    }
    for (int i = start; i < text.length(); i++) {
      char c = text.charAt(i);
      if (c < '0' || c > '9') {
        return null;
      }
    }
    try {
      return Long.parseLong(text);
    } catch (NumberFormatException e) {
      return null;
    }
  }
}
