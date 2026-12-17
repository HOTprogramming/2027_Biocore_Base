package first.lib.subsystems;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleConsumer;
import org.wpilib.command3.Coroutine;
import org.wpilib.system.Timer;

/** A tune for the motors to play: notes, each a pitch (hz, 0 for a rest) and a length (seconds). */
public record Song(List<Note> notes) {
  public record Note(double hz, double seconds) {}

  public Song(Note... notes) {
    this(List.of(notes));
  }

  /**
   * A siren "wail": the pitch sweeps from {@code lowHz} up to {@code highHz} and back, once every
   * {@code cycleSeconds}, for {@code cycles} cycles.
   */
  public static Song siren(double lowHz, double highHz, double cycleSeconds, int cycles) {
    double step = 0.04; // seconds per pitch: two robot loops
    int steps = (int) Math.round(cycleSeconds / step);
    List<Note> notes = new ArrayList<>();
    for (int c = 0; c < cycles; c++) {
      for (int i = 0; i < steps; i++) {
        double rise = 1 - Math.abs(2.0 * i / steps - 1); // 0 -> 1 -> 0 over the cycle
        notes.add(new Note(lowHz + (highHz - lowHz) * rise, step));
      }
    }
    return new Song(notes);
  }

  /** B-string riff from tab (measures 8–11): fretted note first, open B (0) second. */
  public static Song riff() {
    double b0 = 246.94; // fret 0 (B3)
    double f4 = 311.13; // fret 4 (D#4)
    double f5 = 329.63; // fret 5 (E4)
    double f7 = 369.99; // fret 7 (F#4)
    double f8 = 392.00; // fret 8 (G4)
    double f9 = 415.30; // fret 9 (G#4)
    double f10 = 440.00; // fret 10 (A4)
    double f12 = 493.88; // fret 12 (B4)

    double[] movingNotes = {
      f5, f8, f5, f8, f5, f8, f5, f8, // Bar 9
      f12, f10, f9, f10, f9, f7, f9, f5, // Bar 10
      f7, f4, f5, f4, f5, f4, f5, f4 // Bar 11
    };

    List<Note> notes = new ArrayList<>();
    for (double hz : movingNotes) {
      notes.add(new Note(hz, 0.09)); // moving fret note
      notes.add(new Note(b0, 0.09)); // open B pedal note
    }
    return new Song(notes);
  }

  /**
   * Plays the notes in order on {@code tone} (for example a component's {@code tone}). Times are
   * kept from the start of the song, so many short notes don't add up to a longer song.
   */
  public void play(Coroutine coroutine, DoubleConsumer tone) {
    double end = Timer.getTimestamp();
    for (Note note : notes) {
      tone.accept(note.hz());
      end += note.seconds();
      double noteEnd = end;
      coroutine.waitUntil(() -> Timer.getTimestamp() >= noteEnd);
    }
    tone.accept(0);
  }
}
