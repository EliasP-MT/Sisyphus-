#!/usr/bin/env python3
"""Guided demo recording for imitation learning (SO-101 leader -> follower).

The Station records everything continuously. This tool only:
  1. checks the setup (Station, mirroring active, camera frames in inference/normvla),
  2. paces the episodes (GO / STOP / RESET cues with fixed durations),
  3. saves the start/end pointers of the session and prints the dataset-generator command.

It sends no motor command. Teleop must already run: `python3 teleop/teleop.py start --detach`.

    python3 imitation/record_session.py --task "pick up the stick" --episodes 50
"""
from __future__ import annotations

import argparse
import asyncio
import json
import logging
import os
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "teleop"))
import teleop  # noqa: E402  (also puts the vendored station client on sys.path)
from target.gen_python.protobuf.drivers.inferences import normvla  # noqa: E402

STATES_QUEUE = "inference-states"   # dataset-generator -from/-to point into this queue
FRAMES_QUEUE = "inference/normvla"  # what dataset-generator exports (joints + images)


async def tail_id(client, queue: str) -> int | None:
    """Pointer of the newest entry in a queue, as dataset-generator expects it."""
    qr = client.read_from_tail(queue, b"\x01", 1, 1, 4)
    try:
        entry = await asyncio.wait_for(qr.data.get(), 3.0)
    except asyncio.TimeoutError:
        return None
    return int.from_bytes(entry.ID.ID, "little") if entry else None


async def last_frame(client):
    qr = client.read_from_tail(FRAMES_QUEUE, b"\x01", 1, 1, 4)
    try:
        entry = await asyncio.wait_for(qr.data.get(), 3.0)
    except asyncio.TimeoutError:
        return None
    return normvla.FrameReader(memoryview(bytes(entry.Data))) if entry else None


async def preflight(st, follower: str) -> list[str]:
    problems = []
    _, pairs = await st.mirroring_state()
    if not any(follower in t for _, t in pairs):
        problems.append("mirroring is not active -> python3 teleop/teleop.py start --detach")
    motors = st.buses.get(follower, {})
    bad = [i for i, m in motors.items() if i <= 6 and not m.calibrated]
    if not motors:
        problems.append(f"follower bus {follower} not seen by the Station")
    elif bad:
        problems.append(f"follower motors not calibrated: {bad}")
    frame = await last_frame(st.client)
    if frame is None:
        problems.append("no frame in inference/normvla -> camera attached? st3215-bus set in station.yaml?")
    else:
        n_img, n_joint = len(frame.get_images() or []), len(frame.get_joints() or [])
        print(f"  normvla frame: {n_joint} joints, {n_img} image(s)")
        if n_img == 0:
            problems.append("normvla frames have no image -> attach the camera (ls /dev/video*) and restart the Station")
        if n_joint < 6:
            problems.append("normvla frames have <6 joints -> set st3215-bus to the follower serial in station.yaml")
    return problems


class FrameWatch:
    """Follows inference/normvla and keeps (wall time, frame stamp) only; images are never decoded."""
    def __init__(self, client):
        self.q: asyncio.Queue = asyncio.Queue()
        client.follow(FRAMES_QUEUE, self.q)
        self.seen: list[tuple[float, int]] = []
        self.task = asyncio.create_task(self._run())

    async def _run(self):
        while (e := await self.q.get()) is not None:
            f = normvla.FrameReader(memoryview(bytes(e.Data)))
            self.seen.append((time.monotonic(), f.get_monotonic_stamp_ns()))

    def check(self, t0: float, t1: float, max_gap: float, min_rate: float) -> tuple[bool, str]:
        stamps = [s for w, s in self.seen if t0 <= w <= t1]
        if len(stamps) < 2:
            return False, "no camera frame (camera lost?)"
        gaps = [(b - a) / 1e9 for a, b in zip(stamps, stamps[1:])]
        rate = len(stamps) / (t1 - t0)
        ok = max(gaps) <= max_gap and rate >= min_rate
        return ok, f"{len(stamps)} frames, {rate:.1f}/s, max gap {max(gaps):.2f}s"


def cue(text: str):
    print(f"\a\n{'=' * 12}  {text}  {'=' * 12}", flush=True)


async def countdown(seconds: float, label: str):
    end = time.monotonic() + seconds
    while (left := end - time.monotonic()) > 0:
        print(f"\r  {label}: {left:4.1f}s ", end="", flush=True)
        await asyncio.sleep(0.1)
    print()


async def main(a):
    arms = teleop.load_arms()
    follower = a.follower or arms.get("follower")
    if not follower:
        raise SystemExit("follower unknown: pass --follower or run teleop.py identify")
    st = await teleop.Station.connect(a.host)
    await st.wait_frame()

    print(f"Task: {a.task!r}   episodes: {a.episodes}   follower: {follower}")
    problems = await preflight(st, follower)
    if problems:
        print("\nSetup not ready:\n  - " + "\n  - ".join(problems))
        if not a.force:
            os._exit(1)

    out_dir = ROOT / "imitation" / "sessions"
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    log_path = out_dir / f"{stamp}.json"
    session = {"task": a.task, "follower": follower, "episode_s": a.episode, "reset_s": a.reset,
               "start": await tail_id(st.client, STATES_QUEUE), "episodes": []}

    watch = FrameWatch(st.client)
    await asyncio.to_thread(input, "\nArm in REST pose, stick placed. Press Enter to start the session...")
    k, bad = 1, 0
    try:
        while k <= a.episodes:
            print(f"\n--- Episode {k}/{a.episodes} ---")
            await countdown(3, "get ready")
            cue(f"GO  #{k}")
            t0, w0 = await tail_id(st.client, STATES_QUEUE), time.monotonic()
            await countdown(a.episode, "recording")
            t1, w1 = await tail_id(st.client, STATES_QUEUE), time.monotonic()
            ok, info = watch.check(w0, w1, a.max_gap, a.min_rate)
            session["episodes"].append({"n": k, "from": t0, "to": t1, "ok": ok, "camera": info})
            log_path.write_text(json.dumps(session, indent=2))
            if ok:
                cue(f"STOP - OK ({info}) - back to REST, move the stick to the next spot")
                k += 1
            else:
                bad += 1
                cue(f"STOP - BAD, REDO #{k} at the SAME spot ({info})")
                if bad >= 3 and all(not e["ok"] for e in session["episodes"][-3:]):
                    print("3 bad episodes in a row: camera unstable. Stopping. Check `usbipd list` / the Station log.")
                    break
            if k <= a.episodes:
                await countdown(a.reset, "reset")
                if a.pause:
                    await asyncio.to_thread(input, "  Enter for next episode...")
    except KeyboardInterrupt:
        print("\nInterrupted: keeping the episodes already done.")

    session["end"] = await tail_id(st.client, STATES_QUEUE)
    log_path.write_text(json.dumps(session, indent=2))
    name = a.task.lower().replace(" ", "-")
    good = sum(e["ok"] for e in session["episodes"])
    print(f"\nSaved {good} good episodes ({len(session['episodes']) - good} redone) -> {log_path.relative_to(ROOT)}")
    print("Export:\n  ./station/dataset-generator "
          f"-from {session['start']} -to {session['end']} -robot {a.host} "
          f"-episode.duration {int(a.episode)} -episode.min-commands 40 -task \"{a.task}\" -output ~/datasets/{name}-{stamp}")
    print(f"Check:\n  ./station/dataset-mp4 -input ~/datasets/{name}-{stamp}.parquet "
          f"-output ~/datasets/{name}-{stamp}.mp4")
    os._exit(0)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--task", required=True, help='one fixed sentence, e.g. "pick up the stick"')
    p.add_argument("--episodes", type=int, default=50)
    p.add_argument("--episode", type=float, default=15, help="seconds per episode")
    p.add_argument("--reset", type=float, default=8, help="seconds between episodes (Station needs >= 5)")
    p.add_argument("--pause", action="store_true", help="wait for Enter after each reset")
    p.add_argument("--max-gap", type=float, default=0.4, help="max camera frame gap (s); export rejects > 0.5")
    p.add_argument("--min-rate", type=float, default=6.0, help="min camera frames per second")
    p.add_argument("--follower", help="follower bus serial (default: teleop/arms.json)")
    p.add_argument("--host", default="localhost")
    p.add_argument("--force", action="store_true", help="record even if the preflight fails")
    logging.basicConfig(level=logging.WARNING)
    asyncio.run(main(p.parse_args()))
