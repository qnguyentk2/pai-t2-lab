"""Local T2 runs. One indexed, resumable frame per policy tick, no pickle."""

import hashlib
import io
import json
import re
import sqlite3
from contextlib import closing, contextmanager
from datetime import UTC, datetime

import mujoco as mj
import numpy as np
import torch

from . import ROOT
from .sensors import contact_loads

RUNS = ROOT / "logs" / "runs"
STATE = mj.mjtState.mjSTATE_INTEGRATION
MEMORY = ("obs_history", "last_action", "filtered_dof_target", "heading_target", "last_command")


def path_for(name):
    if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_-]{0,79}", name):
        raise ValueError("Use a run name with letters, digits, underscores or dashes")
    return RUNS / f"{name}.sqlite3"


def signature(robot):
    digest = hashlib.sha256()
    for name in (
        "vendor.lock.json",
        "gripper.lock.json",
        "pai_lab/integrated.py",
        "pai_lab/manipulation.py",
        "pai_lab/camera.py",
        "pai_lab/locomotion.py",
        "pai_lab/scenes.py",
        "pai_lab/environment.py",
    ):
        digest.update((ROOT / name).read_bytes())
    if robot.room:
        digest.update(robot.room.path.read_bytes())
    return dict(
        version=1,
        scene="home" if robot.room else "integrated",
        fingerprint=digest.hexdigest(),
        mujoco=mj.__version__,
        torch=str(torch.__version__),
        dt=robot.dt,
    )


def capture(robot):
    m, d = robot.model, robot.data
    c = robot.policy.controller
    state = np.empty(mj.mj_stateSize(m, STATE))
    mj.mj_getState(m, d, state, STATE)
    command = c.vel_command
    # The pinned T2 policy has two optional tensors before its first step.
    memory = {
        key: getattr(c.policy, key).detach().numpy()
        for key in MEMORY
        if getattr(c.policy, key) is not None
    }
    buf = io.BytesIO()
    np.savez_compressed(
        buf,
        state=state,
        torque=d.qfrc_actuator,
        sensors=d.sensordata,
        command=[
            command.lin_vel_x,
            command.ang_vel_yaw,
            robot.grip,
            robot.reach,
            robot.lift,
            *robot.head,
        ],
        clock=[c._step_count, c._elapsed_s, c.is_running],
        **memory,
    )
    return buf.getvalue()


def restore(robot, payload):
    m, d = robot.model, robot.data
    c = robot.policy.controller
    with np.load(io.BytesIO(payload), allow_pickle=False) as frame:
        state = frame["state"]
        if state.shape != (mj.mj_stateSize(m, STATE),) or not np.isfinite(state).all():
            raise ValueError("Invalid MuJoCo state")
        mj.mj_resetData(m, d)
        mj.mj_setState(m, d, state, STATE)
        mj.mj_forward(m, d)
        # Rendering needs derived transforms, continuation needs the original solver seed.
        mj.mj_setState(m, d, state, STATE)
        d.qfrc_actuator[:] = frame["torque"]
        d.sensordata[:] = frame["sensors"]
        speed, turn, robot.grip, robot.reach, robot.lift, *head = frame["command"]
        robot.head[:] = head
        robot.policy.walk(speed, turn)
        steps, elapsed, running = frame["clock"]
        c._step_count, c._elapsed_s, c.is_running = int(steps), float(elapsed), bool(running)
        for key in MEMORY:
            setattr(c.policy, key, torch.from_numpy(frame[key]) if key in frame else None)


class Recorder:
    def __init__(self, db):
        self.db = db
        self.count = 0

    def append(self, robot):
        c = robot.policy.controller.vel_command
        loads = [[*pair, force] for pair, force in contact_loads(robot.model, robot.data).items()]
        self.db.execute(
            "INSERT INTO frames VALUES (?,?,?,?,?,?,?)",
            (
                self.count,
                robot.data.time,
                c.lin_vel_x,
                c.ang_vel_yaw,
                float(robot.data.qpos[2]),
                json.dumps(loads),
                capture(robot),
            ),
        )
        self.count += 1
        if self.count % 50 == 1:
            self.db.commit()


@contextmanager
def record(robot, name, source=None, *, trial=False):
    if not name:
        yield
        return
    path = path_for(name)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.touch(exist_ok=False)
    with closing(sqlite3.connect(path)) as db:
        db.executescript("""
            CREATE TABLE run(metadata TEXT, result TEXT);
            CREATE TABLE frames(frame INTEGER PRIMARY KEY, seconds REAL, speed REAL,
                turn REAL, trunk_z REAL, contacts TEXT, snapshot BLOB);
        """)
        meta = dict(
            signature(robot),
            started=datetime.now(UTC).isoformat(),
            source=source,
            spawn=robot.room.spawn if robot.room else None,
        )
        db.execute("INSERT INTO run VALUES (?, 'running')", (json.dumps(meta),))
        writer = Recorder(db)
        writer.append(robot)
        previous = robot.recorder
        robot.recorder = writer
        try:
            yield
        except RuntimeError:
            db.execute("UPDATE run SET result='failed'")
            raise
        except BaseException:
            db.execute("UPDATE run SET result='interrupted'")
            raise
        else:
            result = "passed" if trial else "completed"
            db.execute("UPDATE run SET result=?", (result,))
        finally:
            robot.recorder = previous
            db.commit()
            print(f"Saved {writer.count} frames to {path}")


class Replay:
    def __init__(self, db, robot):
        self.db = db
        self.robot = robot
        row = db.execute("SELECT metadata, result FROM run").fetchone()
        if not row:
            raise ValueError("Empty run")
        self.metadata, self.result = json.loads(row[0]), row[1]
        for key, value in signature(robot).items():
            if self.metadata.get(key) != value:
                raise ValueError(f"Run mismatch: {key}. Use the original lab and scene.")
        self.last = db.execute("SELECT max(frame) FROM frames").fetchone()[0]
        if self.last is None:
            raise ValueError("No frames in run")

    def seek(self, index):
        if not 0 <= index <= self.last:
            raise ValueError(f"Select a frame from 0 to {self.last}")
        row = self.db.execute(
            "SELECT snapshot, contacts FROM frames WHERE frame=?", (index,)
        ).fetchone()
        if row is None:
            raise ValueError(f"Missing frame {index}")
        restore(self.robot, row[0])
        self.index = index
        self.loads = {(a, b): force for a, b, force in json.loads(row[1])}


@contextmanager
def playback(robot, name):
    path = path_for(name)
    if not path.is_file():
        raise FileNotFoundError(f"Missing run: {path}")
    with closing(sqlite3.connect(path.as_uri() + "?mode=ro", uri=True)) as db:
        yield Replay(db, robot)


def save_snapshot(robot, name):
    with record(robot, name):
        pass
