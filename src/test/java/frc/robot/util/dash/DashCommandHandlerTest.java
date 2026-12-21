package frc.robot.util.dash;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;

import java.util.List;

import org.junit.jupiter.api.Test;

import frc.robot.util.dash.DashState.Drive;

class DashCommandHandlerTest {
  private static final long kBoot = 12345;
  private static final List<String> kOptions = List.of("Left", "Right");

  private final DashCommandHandler handler = new DashCommandHandler(kBoot);
  private String selected;

  private long[] send(Drive drive, String... cmd) {
    return handler.handle(cmd, drive, kOptions, name -> selected = name);
  }

  @Test
  void selectsAnOfferedAutoWhileParked() {
    assertArrayEquals(new long[] { 7, DashCommandHandler.kApplied },
        send(Drive.PARKED, "12345", "7", "auto.select", "Left"));
    assertEquals("Left", selected);
  }

  @Test
  void selectsNone() {
    assertArrayEquals(new long[] { 8, DashCommandHandler.kApplied },
        send(Drive.PARKED, "12345", "8", "auto.select", ""));
    assertEquals("", selected);
  }

  @Test
  void rejectsWhileNotParked() {
    for (Drive drive : new Drive[] { Drive.HOLD, Drive.HUMAN, Drive.AUTO, Drive.FAULT, null }) {
      assertArrayEquals(new long[] { 9, DashCommandHandler.kNotAllowed },
          send(drive, "12345", "9", "auto.select", "Left"));
    }
    assertNull(selected);
  }

  @Test
  void rejectsWrongBootId() {
    assertArrayEquals(new long[] { 10, DashCommandHandler.kWrongBootId },
        send(Drive.PARKED, "999", "10", "auto.select", "Left"));
    assertNull(selected);
  }

  @Test
  void rejectsUnknownCommandAndBadArguments() {
    assertArrayEquals(new long[] { 11, DashCommandHandler.kUnknownCommand },
        send(Drive.PARKED, "12345", "11", "intake.speed", "1"));
    assertArrayEquals(new long[] { 12, DashCommandHandler.kBadArguments },
        send(Drive.PARKED, "12345", "12", "auto.select", "Middle"));
    assertArrayEquals(new long[] { 13, DashCommandHandler.kBadArguments },
        send(Drive.PARKED, "12345", "13", "auto.select"));
    assertNull(selected);
  }

  @Test
  void answersAMalformedCommandWithoutApplyingItOrUsingUpItsNonce() {
    long malformed = DashCommandHandler.kMalformed;
    assertArrayEquals(new long[] { -1, malformed }, send(Drive.PARKED));
    assertArrayEquals(new long[] { -1, malformed }, send(Drive.PARKED, "12345"));
    assertArrayEquals(new long[] { -1, malformed }, send(Drive.PARKED, "12345", "x", "auto.select", "Left"));
    assertArrayEquals(new long[] { -1, malformed }, send(Drive.PARKED, "12345", "", "auto.select", "Left"));
    assertArrayEquals(new long[] { -1, malformed }, send(Drive.PARKED, "12345", "0", "auto.select", "Left"));
    assertArrayEquals(new long[] { -1, malformed }, send(Drive.PARKED, "12345", "-1", "auto.select", "Left"));
    assertArrayEquals(new long[] { -1, malformed },
        send(Drive.PARKED, "12345", "2147483648", "auto.select", "Left"));
    assertArrayEquals(new long[] { 60, malformed }, send(Drive.PARKED, "12345", "60"));
    assertArrayEquals(new long[] { 60, malformed }, send(Drive.PARKED, "boot", "60", "auto.select", "Left"));
    assertNull(selected);

    assertArrayEquals(new long[] { 60, DashCommandHandler.kApplied },
        send(Drive.PARKED, "12345", "60", "auto.select", "Left"));
    assertEquals("Left", selected);
  }

  @Test
  void treatsAnythingButAsciiDecimalAsMalformed() {
    long malformed = DashCommandHandler.kMalformed;
    for (String nonce : new String[] { "\u0667", "\uff17", "\u0661\u0660", "+7", " 7", "7 ", "-", "1e3", "0x7" }) {
      assertArrayEquals(new long[] { -1, malformed }, send(Drive.PARKED, "12345", nonce, "auto.select", "Left"));
    }
    for (String boot : new String[] { "\u0661\u0662\u0663\u0664\u0665", "+12345", " 12345", "-" }) {
      assertArrayEquals(new long[] { 70, malformed }, send(Drive.PARKED, boot, "70", "auto.select", "Left"));
    }
    assertArrayEquals(new long[] { 71, DashCommandHandler.kWrongBootId },
        send(Drive.PARKED, "-12345", "71", "auto.select", "Left"));
    assertArrayEquals(new long[] { -1, malformed },
        send(Drive.PARKED, "12345", "99999999999999999999", "auto.select", "Left"));
    assertNull(selected);

    assertArrayEquals(new long[] { 70, DashCommandHandler.kApplied },
        send(Drive.PARKED, "12345", "70", "auto.select", "Left"));
  }

  @Test
  void neverAppliesTheSameNonceTwice() {
    send(Drive.PARKED, "12345", "20", "auto.select", "Left");
    send(Drive.PARKED, "12345", "21", "auto.select", "Right");
    assertArrayEquals(new long[] { 20, DashCommandHandler.kNotAllowed },
        send(Drive.PARKED, "12345", "20", "auto.select", "Left"));
    assertEquals("Right", selected);
  }

  @Test
  void rejectsAReplayAfterManyNewerCommands() {
    send(Drive.PARKED, "12345", "100", "auto.select", "Left");
    for (int n = 101; n <= 200; n++) {
      send(Drive.PARKED, "12345", Integer.toString(n), "auto.select", "Right");
    }
    assertArrayEquals(new long[] { 100, DashCommandHandler.kNotAllowed },
        send(Drive.PARKED, "12345", "100", "auto.select", "Left"));
    assertEquals("Right", selected);
  }

  @Test
  void rejectsAReplayOfACommandRefusedEarlier() {
    assertArrayEquals(new long[] { 30, DashCommandHandler.kNotAllowed },
        send(Drive.HOLD, "12345", "30", "auto.select", "Left"));
    assertArrayEquals(new long[] { 30, DashCommandHandler.kNotAllowed },
        send(Drive.PARKED, "12345", "30", "auto.select", "Left"));
    assertNull(selected);
  }

  @Test
  void appliesAnIdenticalRetryWithANewNonce() {
    assertArrayEquals(new long[] { 40, DashCommandHandler.kNotAllowed },
        send(Drive.HUMAN, "12345", "40", "auto.select", "Left"));
    assertArrayEquals(new long[] { 41, DashCommandHandler.kApplied },
        send(Drive.PARKED, "12345", "41", "auto.select", "Left"));
    assertArrayEquals(new long[] { 42, DashCommandHandler.kApplied },
        send(Drive.PARKED, "12345", "42", "auto.select", "Left"));
    assertEquals("Left", selected);
  }

  @Test
  void acceptsNoncesThatWrapOrComeFromAnotherDashboard() {
    assertArrayEquals(new long[] { 2147483647, DashCommandHandler.kApplied },
        send(Drive.PARKED, "12345", "2147483647", "auto.select", "Left"));
    assertArrayEquals(new long[] { 1, DashCommandHandler.kApplied },
        send(Drive.PARKED, "12345", "1", "auto.select", "Right"));
    assertArrayEquals(new long[] { 900000, DashCommandHandler.kApplied },
        send(Drive.PARKED, "12345", "900000", "auto.select", ""));
    assertArrayEquals(new long[] { 5000, DashCommandHandler.kApplied },
        send(Drive.PARKED, "12345", "5000", "auto.select", "Left"));
    assertEquals("Left", selected);
  }

  @Test
  void aWrongBootIdDoesNotUseUpTheNonce() {
    send(Drive.PARKED, "999", "50", "auto.select", "Left");
    assertArrayEquals(new long[] { 50, DashCommandHandler.kApplied },
        send(Drive.PARKED, "12345", "50", "auto.select", "Left"));
  }
}
