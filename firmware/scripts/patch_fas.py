# PlatformIO pre-build script: fix a FastAccelStepper 1.2.x bug that makes a
# joint with an EXTERNAL direction pin (J1: direction over TMC2209 UART) keep
# turning the old way after a reversal.
#
# In FastAccelStepper::addQueueEntry(), when a reversal cannot happen yet
# (steps still queued, or the callback said "not yet"), the library queues a
# 2 ms pause and asks the caller to retry. But the pause is tagged with the NEW
# direction. The queue then believes the direction has already changed, so on
# the retry `dir_change_needed` is false, the callback is never called again,
# and the new-direction steps go out with the driver still set the old way.
# The step counter counts one way while the motor turns the other.
#
# It bites most at high feed: the ramp generator runs further ahead, so steps
# are still queued at the moment of reversal.
#
# Fix: tag the pause with the direction the queue already has, so every retry
# goes through the direction check (and the callback) again.

from pathlib import Path

Import("env")  # noqa: F821  (provided by PlatformIO)

BAD = """            .steps = 0,
            .count_up = cmd->count_up};
        res = q->addQueueEntry(&pause_cmd, start);"""
GOOD = """            .steps = 0,
            .count_up = q->queue_end.count_up};  // patched: keep old dir
        res = q->addQueueEntry(&pause_cmd, start);"""


def patch(*_args, **_kwargs):
    libdeps = Path(env.subst("$PROJECT_LIBDEPS_DIR")) / env.subst("$PIOENV")  # noqa: F821
    src = libdeps / "FastAccelStepper" / "src" / "FastAccelStepper.cpp"
    if not src.exists():
        print("patch_fas: FastAccelStepper not installed yet - skipped")
        return
    text = src.read_text(encoding="utf-8")
    if GOOD in text:
        print("patch_fas: FastAccelStepper external-dir patch already applied")
        return
    if BAD not in text:
        raise SystemExit(
            "patch_fas: FastAccelStepper source changed - the external "
            "direction fix could not be applied. Check the 2 ms pause in "
            "addQueueEntry() before building.")
    src.write_text(text.replace(BAD, GOOD, 1), encoding="utf-8")
    print("patch_fas: applied FastAccelStepper external-dir patch")


patch()
