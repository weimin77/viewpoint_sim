"""Playback state tests: the part of the replay controls that needs no window."""
import os
import threading
import time
import unittest
from unittest import mock

from viewpoint_sim import desktop, playback
from viewpoint_sim.playback import MAX_SPEED, MIN_SPEED, Playback


class PlaybackTests(unittest.TestCase):
    def test_speed_is_clamped_to_the_slider_range(self):
        self.assertEqual(Playback(0.001).get_speed(), MIN_SPEED)
        self.assertEqual(Playback(99).get_speed(), MAX_SPEED)
        self.assertEqual(Playback(2.5).get_speed(), 2.5)

    def test_speed_changes_are_read_live(self):
        state = Playback(1.0)
        self.assertEqual(state.get_speed(), 1.0)
        state.speed = 8.0          # what the slider writes
        self.assertEqual(state.get_speed(), 8.0)

    def test_reset_fires_once(self):
        state = Playback()
        state.reset = True
        self.assertTrue(state.take_reset())
        self.assertFalse(state.take_reset())

    def test_reset_clears_pause(self):
        state = Playback()
        state.paused = True
        state.reset = True
        state.take_reset()
        self.assertFalse(state.paused)

    def test_progress_tracks_the_view_being_played(self):
        state = Playback()
        state.start(3)
        self.assertEqual((state.index, state.total, state.view), (0, 3, ''))
        state.at_view(2, 'h01_c0004')
        self.assertEqual((state.index, state.view), (2, 'h01_c0004'))
        state.finish()
        self.assertTrue(state.finished)

    def test_wait_while_paused_returns_immediately_when_reset_is_pending(self):
        state = Playback()
        state.paused = True
        state.reset = True                       # a reset always outranks a pause
        state.wait_while_paused()                # must not block
        self.assertTrue(state.take_reset())

    def test_wait_while_paused_returns_immediately_when_not_paused(self):
        state = Playback()
        state.wait_while_paused()                # must not block
        self.assertFalse(state.paused)


class LabelTests(unittest.TestCase):
    def test_desktop_and_camera_labels_are_english(self):
        root, tk, ttk = mock.Mock(), mock.Mock(), mock.Mock()
        with mock.patch.dict(os.environ, {"VIEWPOINT_LANG": "zh"}), \
                mock.patch("tkinter.font.families", return_value=("Inter",)), \
                mock.patch("tkinter.font.nametofont"):
            app = desktop.SimulationDesktop(
                root, tk, ttk, mock.Mock(), config=None, result="outputs/demo", speed=4
            )
        root.title.assert_called_once_with("Viewpoint Simulation")
        tk.Toplevel.assert_not_called()
        labels = {call.kwargs.get("text") for call in ttk.Label.call_args_list}
        self.assertTrue({"MuJoCo Workcell", "Camera Preview", "Capture & Replay Paths"} <= labels)
        buttons = {call.kwargs["text"]: call.kwargs["style"] for call in ttk.Button.call_args_list}
        self.assertEqual(buttons["Run capture"], "Primary.TButton")
        self.assertEqual(buttons["Replay"], "Secondary.TButton")
        self.assertEqual(buttons["Stop"], "Stop.TButton")
        ttk.Style.return_value.theme_use.assert_called_once_with("clam")
        app.preview.image.configure.assert_called_once_with(
            image="", text="Run capture or replay to see an image."
        )

    def test_replay_controls_labels_are_english(self):
        root = mock.Mock()
        with mock.patch.dict(os.environ, {"VIEWPOINT_LANG": "zh"}), \
                mock.patch("tkinter.Tk", return_value=root), \
                mock.patch("tkinter.Frame"), mock.patch("tkinter.Label"), \
                mock.patch("tkinter.Scale"), mock.patch("tkinter.Button") as button:
            controls = playback.Controls(Playback())
        self.assertTrue(controls.ok)
        root.title.assert_called_once_with("Replay controls")
        labels = {call.kwargs["text"] for call in button.call_args_list}
        self.assertEqual(labels, {"Replay (R)", "Pause (Space)", "Quit (Esc)"})


class StepTests(unittest.TestCase):
    """The frame hook is the only place quit/restart/pause are decided."""

    def test_idle_step_returns(self):
        Playback().step()                     # nothing pending: must not raise

    def test_quit_raises_abort(self):
        state = Playback()
        state.quit = True
        with self.assertRaises(playback.Abort):
            state.step()

    def test_reset_raises_restart_immediately(self):
        state = Playback()
        state.reset = True
        with self.assertRaises(playback.Restart):
            state.step()

    def test_reset_during_pause_raises_restart(self):
        state = Playback()
        state.paused = True

        def press_reset():
            time.sleep(.05)
            state.reset = True

        thread = threading.Thread(target=press_reset, daemon=True)
        thread.start()
        with self.assertRaises(playback.Restart):
            state.step()
        thread.join()

    def test_pause_unblocks_when_the_viewer_closes(self):
        """Closing the 3D window while paused used to block forever."""
        state = Playback()
        state.paused = True
        alive = {'yes': True}
        state.stop_check = lambda: alive['yes']
        finished = threading.Event()

        def waiter():
            state.wait_while_paused()
            finished.set()

        thread = threading.Thread(target=waiter, daemon=True)
        thread.start()
        time.sleep(.1)
        self.assertFalse(finished.is_set())      # parked while the window lives
        alive['yes'] = False
        self.assertTrue(finished.wait(2.0))      # and released when it dies
        self.assertTrue(state.quit)
        thread.join()

    def test_pause_keeps_waiting_while_everything_is_alive(self):
        state = Playback()
        state.paused = True
        state.stop_check = lambda: True
        finished = threading.Event()
        threading.Thread(target=lambda: (state.wait_while_paused(),
                                         finished.set()), daemon=True).start()
        time.sleep(.15)
        self.assertFalse(finished.is_set())
        state.paused = False
        self.assertTrue(finished.wait(2.0))
