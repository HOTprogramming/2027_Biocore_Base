package first.lib.subsystems;

import static org.wpilib.units.Units.Seconds;

import java.util.List;
import java.util.function.DoubleConsumer;
import org.wpilib.command3.Coroutine;

/** A tune for the motors to play: notes, each a pitch (hz, 0 for a rest) and a length (seconds). */
public record Song(List<Note> notes) {
  public record Note(double hz, double seconds) {}

  public Song(Note... notes) {
    this(List.of(notes));
  }

  /** Plays the notes in order on {@code tone} (for example a component's {@code tone}). */
  public void play(Coroutine coroutine, DoubleConsumer tone) {
    for (Note note : notes) {
      tone.accept(note.hz());
      coroutine.wait(Seconds.of(note.seconds()));
    }
    tone.accept(0);
  }
}
