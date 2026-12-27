import signal

from rover_replay import core


class Process:
    pid = 4242

    def __init__(self, command, **kwargs):
        self.command = command
        self.kwargs = kwargs
        self.code = None

    def poll(self):
        return self.code

    def wait(self, timeout=None):
        self.code = 0


def recording(tmp_path, monkeypatch, now):
    signals = []
    monkeypatch.setattr(core.os, "killpg", lambda pid, sig: signals.append((pid, sig)))
    made = []

    def start(command, **kwargs):
        made.append(Process(command, **kwargs))
        return made[-1]

    return core.Recording(tmp_path, 60.0, start, lambda: now[0]), made, signals


def test_records_the_topics_as_mcap_in_its_own_group(tmp_path, monkeypatch):
    tape, made, _ = recording(tmp_path, monkeypatch, [0.0])
    name = tape.start()
    assert made[0].command[:5] == ["ros2", "bag", "record", "--storage", "mcap"]
    assert str(tmp_path / name) in made[0].command
    assert set(core.TOPICS) <= set(made[0].command)
    assert made[0].kwargs == {"start_new_session": True}


def test_a_second_start_changes_nothing_and_stop_interrupts(tmp_path, monkeypatch):
    tape, made, signals = recording(tmp_path, monkeypatch, [0.0])
    assert tape.start() == tape.start()
    assert len(made) == 1
    tape.stop()
    tape.stop()
    assert signals == [(4242, signal.SIGINT)]
    assert tape.name == ""


def test_an_existing_run_is_not_overwritten(tmp_path, monkeypatch):
    (tmp_path / core.run_name(0.0)).mkdir()
    tape, _, _ = recording(tmp_path, monkeypatch, [0.0])
    assert tape.start() == core.run_name(0.0) + "-2"


def test_ends_at_the_time_limit_or_when_the_recorder_dies(tmp_path, monkeypatch):
    now = [0.0]
    tape, made, signals = recording(tmp_path, monkeypatch, now)
    tape.start()
    assert tape.check() is None
    now[0] = 60.0
    assert tape.check() == "the time limit was reached"
    assert signals
    tape.start()
    made[-1].code = 1
    assert tape.check() == "the recorder exited"
    assert tape.name == ""
