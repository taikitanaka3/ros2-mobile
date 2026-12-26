"""However the bridge is stopped, it shuts down in order: that releases the joystick."""

import os
import signal
import threading

import pytest

from ros2mobile_bridge.output import WaitingOutput

SIGHUP = getattr(signal, "SIGHUP", None)


@pytest.mark.parametrize("name", ["SIGINT", "SIGTERM", "SIGHUP"])
def test_signals_end_the_wait_and_do_not_cut_off_the_shutdown(name) -> None:
    number = getattr(signal, name, None)
    if number is None:
        pytest.skip(f"no {name} here")
    before = signal.getsignal(number)
    output = WaitingOutput()
    threading.Timer(0.1, os.kill, (os.getpid(), number)).start()
    output.spin()
    os.kill(os.getpid(), number)  # a second one, while shutting down
    output.close()
    assert signal.getsignal(number) == before


@pytest.mark.skipif(SIGHUP is None, reason="no SIGHUP here")
def test_nohup_stays_in_effect() -> None:
    before = signal.signal(SIGHUP, signal.SIG_IGN)
    try:
        output = WaitingOutput()
        output.stop()
        output.spin()
        assert signal.getsignal(SIGHUP) == signal.SIG_IGN
        output.close()
    finally:
        signal.signal(SIGHUP, before)
