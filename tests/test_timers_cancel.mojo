# tier: unit
"""Cancelling a pending timer must not leave a mark behind (audit finding, 2026-11): `canceled` is a lazy-deletion
set, and the entry it marked used to be skipped and dropped while the mark stayed forever, so a program that schedules
and cancels timers grew the Dict without bound. The fired sequence must not change (test_timers is the parity test).
`_stale[Q]` (issue #241): cancelling a one-shot that already fired, a cancelled timer that was already dropped, or the
same pending handle twice keeps the marks at most `2 * queued + 64` (the purge in `cancel`)."""

from harness.runner import Suite
from scheduler.timers import TimerHeap, TimerWheel, TimerFire, TimerHandle

comptime N = 2000


def _heap(mut s: Suite) raises:
    var q = TimerHeap()
    var handles = List[TimerHandle]()
    for i in range(N):
        var h = q.schedule(10 + (i % 50), i)
        handles.append(h)
    for i in range(N):
        if i % 4 != 0:
            q.cancel(handles[i])
    s.eqi(len(q.canceled), N - N // 4, "heap: every cancel of a pending timer leaves a mark until its tick")
    var fired = List[TimerFire]()
    q.advance(100, fired)
    s.eqi(len(fired), N // 4, "heap: the uncancelled quarter fires")
    s.eqi(len(q.canceled), 0, "heap: after the cancelled entries were reached no mark is left")
    # a repeating timer cancelled while pending
    var r = q.schedule(5, 999, repeat_every=3)
    q.cancel(r)
    var again = List[TimerFire]()
    q.advance(50, again)
    s.eqi(len(again), 0, "heap: a cancelled repeating timer does not fire")
    s.eqi(len(q.canceled), 0, "heap: ...and leaves no mark")


def _wheel(mut s: Suite) raises:
    var q = TimerWheel()
    var handles = List[TimerHandle]()
    for i in range(N):
        var h = q.schedule(10 + (i % 50), i)
        handles.append(h)
    # far entries (beyond the near ring) take the cascade path
    for i in range(200):
        var h = q.schedule(1000 + i * 7, 10000 + i)
        handles.append(h)
    for i in range(len(handles)):
        if i % 4 != 0:
            q.cancel(handles[i])
    var marked = len(q.canceled)
    s.check(marked > 0, "wheel: cancels are marked")
    var fired = List[TimerFire]()
    q.advance(3000, fired)
    s.eqi(len(fired), len(handles) // 4, "wheel: the uncancelled quarter fires")
    s.eqi(len(q.canceled), 0, "wheel: after the cancelled entries were reached (near and far ring) no mark is left")


def _stale_heap(mut s: Suite) raises:
    var q = TimerHeap()
    var fired = List[TimerFire]()
    var hs = List[TimerHandle]()
    for i in range(N):
        hs.append(q.schedule(1 + i % 7, i))
    q.advance(10, fired)
    s.eqi(len(fired), N, "heap stale: every one-shot fired")
    for i in range(N):
        q.cancel(hs[i])  # already fired
        q.cancel(hs[i])
    s.check(len(q.canceled) <= 64, "heap stale: 4000 cancels of fired one-shots keep at most 64 marks")
    var a = q.schedule(5, 1)
    q.cancel(a)
    q.cancel(a)  # twice while pending
    s.check(a.seq in q.canceled, "heap stale: a double cancel keeps the pending mark")
    q.advance(10, fired)
    q.cancel(a)  # after it was dropped
    s.check(len(q.canceled) <= 64, "heap stale: cancel after the drop stays within the bound")
    var r = q.schedule(2, 2, repeat_every=3)
    var before = len(fired)
    q.advance(9, fired)
    s.eqi(len(fired) - before, 3, "heap stale: the repeating timer fires 3 times in 9 ticks")
    q.cancel(r)
    q.advance(5, fired)
    s.check(r.seq not in q.canceled, "heap stale: a cancelled repeating timer's mark goes with its entry")
    s.eqi(len(q.entries), 0, "heap stale: nothing queued")


def _stale_wheel(mut s: Suite) raises:
    var q = TimerWheel()
    var fired = List[TimerFire]()
    var hs = List[TimerHandle]()
    for i in range(N):
        hs.append(q.schedule(1 + i % 7 + (600 if i % 5 == 0 else 0), i))  # a fifth through the far ring
    q.advance(700, fired)
    s.eqi(len(fired), N, "wheel stale: every one-shot fired")
    s.eqi(q.queued, 0, "wheel stale: nothing queued")
    for i in range(N):
        q.cancel(hs[i])
        q.cancel(hs[i])
    s.check(len(q.canceled) <= 64, "wheel stale: 4000 cancels of fired one-shots keep at most 64 marks")
    var a = q.schedule(400, 1)  # far ring
    q.cancel(a)
    q.cancel(a)
    s.check(a.seq in q.canceled, "wheel stale: a double cancel keeps the pending mark")
    q.advance(500, fired)
    q.cancel(a)
    s.check(len(q.canceled) <= 64, "wheel stale: cancel after the drop stays within the bound")
    var r = q.schedule(2, 2, repeat_every=300)
    var before = len(fired)
    q.advance(900, fired)
    s.eqi(len(fired) - before, 3, "wheel stale: the repeating timer fires 3 times in 900 ticks")
    q.cancel(r)
    q.advance(400, fired)
    s.check(r.seq not in q.canceled, "wheel stale: a cancelled repeating timer's mark goes with its entry")
    s.eqi(q.queued, 0, "wheel stale: nothing queued")


def main() raises:
    var s = Suite("timers_cancel")
    _heap(s)
    _wheel(s)
    _stale_heap(s)
    _stale_wheel(s)
    s.finish()
