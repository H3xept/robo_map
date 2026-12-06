"""The simulated lamp: the far end of lampos.py and lamp_control.py, in the station, with no lamp, no lampOS kit and no SDK.

One Body per lamp name holds the pose of the head, the motion that plays, the body lease, the light claims and the
voice. Two faces read and change the same Body:
- Bridge, as the bridge of the lampOS kit (`import lamp`) that lampos.watch uses: gestures, light, voice/say, and the
  topics of lampos.TOPICS.
- Client, as the async lamp-control SDK client (`lampos.Lamp`) that lamp_control.Controller uses: the body lease,
  move, joints, stop, and the body.state and lease events.
So a lamp_move under the control lease shows on body/joint_states of the bridge, and a gesture asked while the control
link holds the body is dropped `busy`, as on a lamp.

Motions take the time that they take on a lamp: a gesture as long as the kit's table says, a move (frames - 1) x
step_ms. `pace` above 1 plays motions and speech faster, for tests. A lease lapses when nobody renews it, and its
holder hears `lost`. Only Bridge (its topic thread) and Client (an asyncio task for its events) run anything; their
close() ends it.
"""
import asyncio
import bisect
import itertools
import math
import threading
import time
from datetime import datetime, timezone

from robomap.station.lampos import COLOURS

# The body's own gestures (the kit's README, "Moves and gestures"): seconds, and the path of the head between the
# standing pose at both ends, as (share of the time, yaw degrees, pitch degrees).
GESTURES = {
    'nod': (3., ((.25, 0, -15), (.5, 0, 2), (.75, 0, -10))),
    'headshake': (5., ((.2, 20, -3), (.4, -20, -3), (.6, 15, -3), (.8, -15, -3))),
    'greeting': (5., ((.3, 5, 20), (.7, -5, 18))),
    'laugh': (4.5, ((.2, 0, 15), (.4, 0, 8), (.6, 0, 15), (.8, 0, 8))),
    'shy': (6., ((.3, -15, -20), (.7, -12, -18))),
    'stretching': (6.5, ((.4, 0, 25), (.7, 0, 25))),
}
REACH = {'yaw': (-42., 42.), 'pitch': (-20., 28.)}   # the body holds every pose inside its own reach
HOME_DEG_S = 30.          # after a motion, the head goes back to the standing pose this fast
LOOK_DEG_S = 60.          # the fastest look of a joints target
TOPICS = {'body/joint_states': .1, 'body/hand': .25, 'expression/state': .2, 'light/drawn': .5, 'body/limits': 4.,
          'room/presence': 1., 'body/gesture': 0.}     # seconds between two messages; body/gesture as it happens
PUBLISH_S = .05
TELL_S = .1               # body.state of the control link, 10 a second
JOINTS = ('base_yaw', 'shoulder', 'elbow', 'head_roll', 'head_pitch')   # the order of body/joint_states
HOME_RAD = {'base_yaw': -.006, 'shoulder': .005, 'elbow': .002, 'head_roll': -.009, 'head_pitch': -.052}
LIMITS = {'acceleration': 1800., 'force': 600, 'heat_stop': 69, 'speed': 300., 'stands': True, 'joints': [
    {'name': 'base_yaw', 'home': 2044, 'min': 1564, 'max': 2524},
    {'name': 'shoulder', 'folded': 2048, 'stand': 2641, 'min': 1628, 'max': 3061},
    {'name': 'elbow', 'folded': 2048, 'stand': 2579, 'min': 1628, 'max': 2999},
    {'name': 'head_roll', 'home': 2047, 'min': 2046, 'max': 2048},
    {'name': 'head_pitch', 'home': 2014, 'min': 1786, 'max': 2242}]}
DARK = {'on': False, 'colour': 'warm', 'level': 3}
LEASE_PARTS = ('body', 'light', 'voice')
LEASE_MAX_MS = 600_000

# The move check of the SDK (lampos/moves.py at the pinned commit), so that a simulated move is refused and made as on
# a lamp without the SDK. A frame: [head pitch, head roll, base yaw, shoulder, elbow] in counts from the standing pose.
MOVE_STEP_MS = (40, 1_000)
MOVE_FRAMES_MIN = 2
MOVE_LASTS_MS = (1_500, 10_000)
MOVE_FARTHEST = (1_300, 1_300, 1_300, 1_000, 1_000)
MOVE_FASTEST = (900., 1_300., 1_000., 800., 800.)
POSE_JOINTS = ('pitch', 'roll', 'yaw', 'shoulder', 'elbow')
POSE_SIGN = (-1, 1, 1, 1, 1)          # the head looks up with fewer counts
COUNTS_PER_DEGREE = 4_096 / 360
POSES_STEP_MS = 50
POSES_SPEED_SHARE = .8
POSES_SHORTEST_EASE_MS = 400


class LampError(Exception):
    """A refusal of the lamp, or a lost connection: `code` as the protocol names it, `why` in its words."""
    def __init__(self, code, why):
        super().__init__(f'{code}: {why}')
        self.code, self.why = code, why


def move_why(step_ms, frames):
    """Why the body refuses a move of these frames, at its first problem; None for a move that it plays."""
    if not MOVE_STEP_MS[0] <= step_ms <= MOVE_STEP_MS[1]:
        return f'step_ms {step_ms} is not from 40 to 1000'
    lasts = max(len(frames) - 1, 0) * step_ms
    if not MOVE_LASTS_MS[0] <= lasts <= MOVE_LASTS_MS[1]:
        return f'it lasts {lasts} ms, not 1500 to 10000'
    if not frames or frames[0] != [0] * 5 or frames[-1] != [0] * 5:
        return 'it does not begin and end at nothing'
    step = step_ms / 1000
    for at, (before, after) in enumerate(zip(frames, frames[1:]), start=1):
        for joint in range(5):
            if abs(after[joint]) > MOVE_FARTHEST[joint]:
                return f'frame {at} takes joint {joint} {after[joint]} counts, farther than {MOVE_FARTHEST[joint]}'
            speed = abs(after[joint] - before[joint]) / step
            if speed > MOVE_FASTEST[joint] + 2 / step:
                return f'frame {at} asks joint {joint} for {speed:.0f} counts a second, faster than {MOVE_FASTEST[joint]:.0f}'
    return None


def move_refusal(step_ms, frames):
    """lamp-control's refusal of a `move`, as bad_request: its own shape first, then the body's check."""
    if type(step_ms) is not int or not MOVE_STEP_MS[0] <= step_ms <= MOVE_STEP_MS[1]:
        return f'step_ms: from {MOVE_STEP_MS[0]} to {MOVE_STEP_MS[1]}'
    if not isinstance(frames, list) or len(frames) < MOVE_FRAMES_MIN:
        return f'frames: at least {MOVE_FRAMES_MIN}'
    if any(not isinstance(frame, list) or len(frame) != 5 or any(type(value) is not int for value in frame) for frame in frames):
        return 'frames: each frame is five whole numbers of counts'
    if frames[0] != [0] * 5 or frames[-1] != [0] * 5:
        return 'frames: start and end at home, all five 0'
    why = move_why(step_ms, frames)
    return None if why is None else f'frames: a move this body cannot play: {why}'


def steps(ms, step_ms):
    return max(1, math.ceil(ms / step_ms - 1e-9))


def poses_to_frames(poses, hold_ms, step_ms=POSES_STEP_MS):
    """The frames of one move from the standing pose through each of `poses` and back, eased, each pose held `hold_ms`:
    the SDK's poses_to_frames. ValueError, before anything is sent, for poses that the body would refuse."""
    if type(hold_ms) is not int or not 0 <= hold_ms <= MOVE_LASTS_MS[1]:
        raise ValueError(f'hold_ms must be a whole number from 0 to {MOVE_LASTS_MS[1]}')
    if not isinstance(poses, (list, tuple)) or not poses:
        raise ValueError('poses: at least one pose')
    points = [[0] * 5]
    for at, pose in enumerate(poses, start=1):
        if not isinstance(pose, dict) or not pose:
            raise ValueError(f"pose {at}: name at least one of {', '.join(POSE_JOINTS)}, in degrees")
        point = [0] * 5
        for name, degrees in pose.items():
            if name not in POSE_JOINTS:
                raise ValueError(f"pose {at}: {name!r} is not a joint: {', '.join(POSE_JOINTS)}")
            if type(degrees) not in (int, float) or not math.isfinite(degrees):
                raise ValueError(f'pose {at}: {name} must be a number of degrees')
            joint = POSE_JOINTS.index(name)
            counts = round(POSE_SIGN[joint] * degrees * COUNTS_PER_DEGREE)
            if abs(counts) > MOVE_FARTHEST[joint]:
                reach = MOVE_FARTHEST[joint] / COUNTS_PER_DEGREE
                raise ValueError(f'pose {at}: {name} {degrees:g}° is farther than a move may take it, {reach:.1f}° either way')
            point[joint] = counts
        points.append(point)
    points.append([0] * 5)
    # Each ease is a half cosine: its peak speed is pi/2 times its mean speed.
    eases = []
    for before, after in zip(points, points[1:]):
        ms = POSES_SHORTEST_EASE_MS
        for joint in range(5):
            ms = max(ms, math.pi / 2 * abs(after[joint] - before[joint]) / (MOVE_FASTEST[joint] * POSES_SPEED_SHARE) * 1000)
        eases.append(steps(ms, step_ms))
    hold_steps = round(hold_ms / step_ms)
    held = hold_steps * len(poses)
    shortest = steps(MOVE_LASTS_MS[0], step_ms)
    if sum(eases) + held < shortest:
        # Too quick for a move: slow every ease alike.
        stretch = (shortest - held) / sum(eases)
        eases = [steps(count * stretch * step_ms, step_ms) for count in eases]
    lasts = (sum(eases) + held) * step_ms
    if lasts > MOVE_LASTS_MS[1]:
        raise ValueError(f'these poses take {lasts} ms at the body\'s speeds, longer than a move\'s {MOVE_LASTS_MS[1]}')
    frames = [[0] * 5]
    for index, count in enumerate(eases):
        before, after = points[index], points[index + 1]
        for k in range(1, count + 1):
            share = (1 - math.cos(math.pi * k / count)) / 2
            frames.append([round(a + (b - a) * share) for a, b in zip(before, after)])
        if index < len(poses):
            frames.extend([list(after) for _ in range(hold_steps)])
    why = move_why(step_ms, frames)
    if why is not None:
        raise ValueError(f'these poses make a move the body would refuse: {why}')
    return frames


def clamp(axis, degrees):
    low, high = REACH[axis]
    return max(low, min(high, degrees))


class Motion:
    """One motion of the body: a gesture, a move or a look. `points`: (seconds from its start, yaw, pitch)."""
    def __init__(self, kind, name, owner, source, began, points, held=False):
        self.kind, self.name, self.owner, self.source = kind, name, owner, source
        self.began, self.points = began, points
        self.times = [t for t, _, _ in points]
        self.lasts = math.inf if held else points[-1][0]     # a look holds its target while its lease lasts
        self.ended = None                                     # {'how', 'why'} once it ended

    def at(self, now):
        t = max(0., now - self.began)
        if t >= self.times[-1]:
            return self.points[-1][1:]
        i = bisect.bisect_right(self.times, t)
        (t0, y0, p0), (t1, y1, p1) = self.points[i - 1], self.points[i]
        share = (t - t0) / (t1 - t0)
        return y0 + (y1 - y0) * share, p0 + (p1 - p0) * share


class Body:
    """The one simulated lamp that the bridge and the control client share. Thread safe; it owns no thread."""
    def __init__(self, name, clock=time.monotonic):
        self.name = name
        self.clock = clock
        self.pace = 1.                    # above 1: motions and speech play faster, for tests
        self.muted = False                # voice/say answers refused, as a muted lamp
        self._lock = threading.Lock()
        self._ids = itertools.count(1)
        self._started = clock()
        self._motion = None
        self._rest = (0., 0., self._started)  # where the last motion left the head, and when
        self._lease = None                # {'id', 'owner', 'parts', 'until', 'why'}
        self._lost = []                   # (owner, lease, why): lost leases that their holder has not heard yet
        self._gestures = []               # body/gesture messages: (sequence, message), the newest 64
        self._sequence = 0
        self._stamps = itertools.count(1)  # the sequence of expression/state
        self._claims = []                 # light claims, newest last
        self._talking_until = 0.

    # Inside the lock.

    def _settle(self, now):
        if self._lease and now >= self._lease['until']:
            self._lose('expired', now)
        if self._motion and now - self._motion.began >= self._motion.lasts:
            self._end('finished', 'the body played it out', now)
        self._claims = [claim for claim in self._claims if claim['until'] > now]

    def _pose(self, now):
        if self._motion:
            yaw, pitch = self._motion.at(now)
        else:
            yaw, pitch, at = self._rest
            back = HOME_DEG_S * (now - at)
            yaw, pitch = (math.copysign(max(0., abs(value) - back), value) for value in (yaw, pitch))
        return clamp('yaw', yaw), clamp('pitch', pitch)

    def _event(self, name, state, source, **more):
        self._sequence += 1
        self._gestures = [*self._gestures[-63:], (self._sequence, {'name': name, 'state': state, 'source': source, **more})]

    def _start(self, motion):
        self._motion = motion
        if motion.kind != 'look':
            self._event(motion.name, 'began', motion.source)

    def _end(self, how, why, now):
        motion, self._motion = self._motion, None
        self._rest = (*self._pose_of(motion, now), now)
        motion.ended = {'how': how, 'why': why}
        if motion.kind != 'look':
            self._event(motion.name, 'over', motion.source, **({'why': 'ended: ' + why} if how != 'finished' else {}))

    def _pose_of(self, motion, now):
        yaw, pitch = motion.at(now)
        return clamp('yaw', yaw), clamp('pitch', pitch)

    def _lose(self, why, now, *, tell=True):
        lease, self._lease = self._lease, None
        if tell:
            self._lost.append((lease['owner'], lease['id'], why))
        if self._motion and self._motion.owner is lease['owner']:
            self._end('cut_short', why, now)

    def _held(self, owner, lease):
        """Refuse unless `owner` holds the body, by `lease` when it names one."""
        if not self._lease or (lease is not None and (self._lease['owner'] is not owner or self._lease['id'] != lease)):
            raise (LampError('no_lease', 'hold a body lease first') if lease is None
                   else LampError('lease_lost', 'this lease is not held: the lamp took the body back or it lapsed'))
        if self._lease['owner'] is not owner:
            raise LampError('busy', 'another computer holds the body: ' + str(self._lease['why']))
        if 'body' not in self._lease['parts']:
            raise LampError('no_lease', 'this lease does not hold the body')

    # The body, as both faces see it.

    def pose(self):
        """yaw and pitch of the head now, in degrees from the standing pose, and the motion that plays (its name or '')."""
        with self._lock:
            now = self.clock()
            self._settle(now)
            return (*self._pose(now), self._motion.name if self._motion else '')

    def playing(self):
        return self.pose()[2]

    def ended(self, motion):
        with self._lock:
            self._settle(self.clock())
            return motion.ended

    def gesture(self, name, source):
        """Start a gesture; it replaces one that plays. A body that a lease holds drops it, as busy."""
        with self._lock:
            now = self.clock()
            self._settle(now)
            seconds, path = GESTURES[name]
            seconds /= self.pace
            if self._lease and 'body' in self._lease['parts']:
                motion = Motion('gesture', name, None, source, now, [(0, 0, 0)])
                why = 'dropped: busy, control'
                motion.ended = {'how': 'dropped', 'why': why}
                self._event(name, 'dropped', source, why=why, by='control')
                return motion
            yaw, pitch = self._pose(now)
            if self._motion:
                self._end('cut_short', 'replaced by a newer motion', now)
            points = [(0., yaw, pitch), *((share * seconds, y, p) for share, y, p in path), (seconds, 0., 0.)]
            motion = Motion('gesture', name, None, source, now, points)
            self._start(motion)
            return motion

    def take(self, owner, parts, for_ms, why):
        if (not isinstance(parts, list) or not parts or any(part not in LEASE_PARTS for part in parts)
                or type(for_ms) is not int or not 1 <= for_ms <= LEASE_MAX_MS):
            raise LampError('bad_request', f"parts: some of {', '.join(LEASE_PARTS)}; for_ms: 1 to {LEASE_MAX_MS}")
        with self._lock:
            now = self.clock()
            self._settle(now)
            if self._lease:
                raise LampError('busy', 'your own earlier lease holds the body' if self._lease['owner'] is owner
                                else 'another computer holds the body: ' + str(self._lease['why']))
            self._lease = {'id': f'l_{next(self._ids)}', 'owner': owner, 'parts': list(parts), 'until': now + for_ms / 1000,
                           'why': why}
            if 'body' in parts and self._motion and self._motion.kind == 'gesture':
                self._end('cut_short', 'the body lease took it', now)
            return self._lease['id']

    def renew(self, owner, lease, for_ms):
        if type(for_ms) is not int or not 1 <= for_ms <= LEASE_MAX_MS:
            raise LampError('bad_request', f'for_ms: 1 to {LEASE_MAX_MS}')
        with self._lock:
            now = self.clock()
            self._settle(now)
            self._held(owner, lease)
            self._lease['until'] = now + for_ms / 1000

    def release(self, owner, lease):
        with self._lock:
            now = self.clock()
            self._settle(now)
            if self._lease and self._lease['owner'] is owner and self._lease['id'] == lease:
                self._lose('released', now, tell=False)

    def take_back(self, why='conversation'):
        """The lamp takes the body back from the computer that holds it, as a conversation or a hand does."""
        with self._lock:
            now = self.clock()
            self._settle(now)
            if self._lease:
                self._lose(why, now)

    def lost(self, owner):
        """The leases of `owner` that it lost since it last asked: (lease, why)."""
        with self._lock:
            self._settle(self.clock())
            mine = [(lease, why) for holder, lease, why in self._lost if holder is owner]
            self._lost = [lost for lost in self._lost if lost[0] is not owner]
            return mine

    def look(self, owner, lease, targets, within_ms):
        """A joints target under our lease: the head turns there and holds it while the lease lasts."""
        if (not isinstance(targets, dict) or not targets or any(name not in POSE_JOINTS for name in targets)
                or any(type(value) not in (int, float) or not math.isfinite(value) for value in targets.values())
                or type(within_ms) is not int or within_ms < 0):
            raise LampError('bad_request', f"targets: degrees of {', '.join(POSE_JOINTS)}; within_ms: 0 or more")
        with self._lock:
            now = self.clock()
            self._settle(now)
            self._held(owner, lease)
            yaw, pitch = self._pose(now)
            wanted = targets.get('yaw', yaw), targets.get('pitch', pitch)
            goal = clamp('yaw', wanted[0]), clamp('pitch', wanted[1])
            seconds = max(within_ms / 1000, max(abs(goal[0] - yaw), abs(goal[1] - pitch)) / LOOK_DEG_S, 1e-3)
            if self._motion:
                self._end('cut_short', 'another look', now)
            self._start(Motion('look', 'look', owner, 'control', now, [(0., yaw, pitch), (seconds, *goal)], held=True))
            return {'yaw': goal[0], 'pitch': goal[1], **({'clamped': True} if goal != wanted else {})}

    def move(self, owner, frames, step_ms):
        """A move of frames under our body lease; it replaces our look."""
        why = move_refusal(step_ms, frames)
        if why:
            raise LampError('bad_request', why)
        with self._lock:
            now = self.clock()
            self._settle(now)
            self._held(owner, None)
            if self._motion:
                self._end('cut_short', 'replaced by a newer motion', now)
            step = step_ms / 1000 / self.pace
            points = [(i * step, POSE_SIGN[2] * frame[2] / COUNTS_PER_DEGREE, POSE_SIGN[0] * frame[0] / COUNTS_PER_DEGREE)
                      for i, frame in enumerate(frames)]
            motion = Motion('move', 'control', owner, 'control', now, points)
            self._start(motion)
            return motion

    def stop(self, owner):
        """End the own move or look of `owner` now. Never a gesture or another computer's motion."""
        with self._lock:
            now = self.clock()
            self._settle(now)
            if self._motion and self._motion.owner is owner:
                self._end('cut_short', 'stop', now)

    def forget(self, owner):
        """The connection of `owner` closed: its lease and its motion end."""
        with self._lock:
            now = self.clock()
            self._settle(now)
            if self._lease and self._lease['owner'] is owner:
                self._lose('the connection closed', now, tell=False)
            self._lost = [lost for lost in self._lost if lost[0] is not owner]

    def light(self, owner, colour, level, seconds):
        with self._lock:
            now = self.clock()
            self._settle(now)
            claim = {'owner': owner, 'colour': colour, 'level': level, 'until': math.inf if seconds is None else now + seconds}
            self._claims.append(claim)
            return claim

    def give_back(self, claim):
        with self._lock:
            self._claims = [other for other in self._claims if other is not claim]

    def give_back_all(self, owner):
        with self._lock:
            self._claims = [claim for claim in self._claims if claim['owner'] is not owner]

    def drawn(self):
        """What the ring shows: the newest light claim, else the dark base setting."""
        with self._lock:
            self._settle(self.clock())
            if not self._claims:
                return dict(DARK)
            return {'on': True, 'colour': self._claims[-1]['colour'], 'level': self._claims[-1]['level']}

    def say(self, text, expires_s):
        """Queue words. Returns (seconds until they are said, the outcome)."""
        with self._lock:
            now = self.clock()
            if self.muted:
                return 0., {'outcome': 'refused', 'why': 'the lamp is muted'}
            if not text.strip():
                return 0., {'outcome': 'unsaid', 'why': 'no words'}
            begin = max(now, self._talking_until)
            if begin - now > expires_s:
                return 0., {'outcome': 'expired'}
            self._talking_until = begin + (.5 + .35 * len(text.split())) / self.pace
            return self._talking_until - now, {'outcome': 'spoken'}

    def talking(self):
        with self._lock:
            return self.clock() < self._talking_until

    def gestures_after(self, sequence):
        """The body/gesture messages after `sequence`, and the newest sequence."""
        with self._lock:
            self._settle(self.clock())
            return [message for at, message in self._gestures if at > sequence], self._sequence

    def message(self, topic):
        """The latest message of one topic of the bridge."""
        now = self.clock()
        if topic == 'body/joint_states':
            with self._lock:
                self._settle(now)
                yaw, pitch = self._pose(now)
                before = self._pose(now - .05) if self._motion else (yaw, pitch)
            offset = {'base_yaw': math.radians(yaw), 'head_pitch': -math.radians(pitch)}
            speed = {'base_yaw': math.radians(yaw - before[0]) / .05, 'head_pitch': -math.radians(pitch - before[1]) / .05}
            position = [HOME_RAD[joint] + offset.get(joint, 0.) for joint in JOINTS]
            return {'name': list(JOINTS), 'position': position, 'commanded': position,
                    'velocity': [speed.get(joint, 0.) for joint in JOINTS],
                    'effort': [.03 if joint in speed and speed[joint] else 0. for joint in JOINTS]}
        if topic == 'body/hand':
            return {'pushed': False, 'since_us': 0}
        if topic == 'expression/state':
            playing = self.playing()
            return {'stamp': {'clock_id': 'simulated', 'at_us': int(now * 1e6), 'sequence': next(self._stamps)},
                    'enabled': True, 'behaviours': [f'gesture:{playing}' if playing else 'idle'], 'missing': [],
                    'warnings': [], 'body': True, 'light': True, 'asleep': False}
        if topic == 'light/drawn':
            return self.drawn()
        if topic == 'body/limits':
            return LIMITS
        if topic == 'room/presence':
            return {'someone': False, 'nobody_s': int(now - self._started)}
        raise LampError('unknown_topic', f'no topic {topic!r} on this lamp')


_bodies = {}
_bodies_lock = threading.Lock()


def body(name):
    """The one simulated lamp of this name, made on first use. Its bridge and its control client share it."""
    with _bodies_lock:
        return _bodies.setdefault(name, Body(name))


class Glow:
    """A light that a program borrowed, as the kit's: `shown` is the ring's word, None without a wait."""
    def __init__(self, body, claim, shown):
        self._body, self._claim, self.shown = body, claim, shown

    def release(self):
        self._body.give_back(self._claim)


class Bridge:
    """The developer bridge of the lampOS kit, as lampos.watch uses it. One thread publishes the topics."""
    def __init__(self, body):
        self.body = body
        self._subscribers = {}
        self._lock = threading.Lock()
        self._closed = threading.Event()
        self._thread = threading.Thread(target=self._publish, name=f'simulated lamp {body.name}', daemon=True)
        self._thread.start()

    @property
    def closed(self):
        return self._closed.is_set()

    def _open(self):
        if self.closed:
            raise LampError('not_connected', 'no lamp: the connection closed')

    def subscribe(self, topic, callback, queue_size=1):
        self._open()
        if topic not in TOPICS:
            raise LampError('unknown_topic', f'no topic {topic!r} on this lamp')
        with self._lock:
            self._subscribers.setdefault(topic, []).append(callback)

    def gesture(self, name, *, wait=True, priority=None, source=None):
        self._open()
        if name not in GESTURES:
            raise ValueError(f"no gesture {name!r}: {', '.join(GESTURES)}")
        motion = self.body.gesture(name, source or 'bridge')
        if not wait:
            return {'sent': True}
        while (ended := self.body.ended(motion)) is None:
            if self._closed.wait(PUBLISH_S):
                raise LampError('not_connected', 'no lamp: the connection closed')
        if ended['how'] != 'finished':
            raise LampError('service', f"the body {'dropped' if ended['how'] == 'dropped' else 'ended'} {name}: {ended['why']}")
        return {'name': name, 'state': 'over'}

    def call(self, name, request, timeout=30):
        self._open()
        if not isinstance(request, dict):
            raise TypeError('a request is a dict')
        if name == 'body/mood' and 'gesture' in request:
            return self.gesture(request['gesture'], wait=False, source=request.get('source'))
        if name != 'voice/say':
            raise LampError('unknown_service', f'no service {name!r} on this simulated lamp')
        seconds, outcome = self.body.say(str(request.get('text', '')), request.get('expires_in_ms', 30_000) / 1000)
        if seconds > timeout:
            self._closed.wait(timeout)
            raise LampError('timeout', f'no answer from voice/say within {timeout} s')
        if self._closed.wait(seconds):
            raise LampError('not_connected', 'no lamp: the connection closed')
        return outcome

    def light(self, colour, level, *, seconds=None, source=None, priority=None, wait=True):
        self._open()
        if colour not in COLOURS or type(level) is not int or not 1 <= level <= 5:
            raise ValueError(f"light: a colour of {', '.join(COLOURS)} and a level from 1 to 5")
        return Glow(self.body, self.body.light(self, colour, level, seconds), True if wait else None)

    def close(self):
        self._closed.set()
        self.body.give_back_all(self)
        if threading.current_thread() is not self._thread:
            self._thread.join(timeout=2)

    def _publish(self):
        due = dict.fromkeys(TOPICS, 0.)
        _, sequence = self.body.gestures_after(math.inf)
        while not self._closed.is_set():
            with self._lock:
                subscribers = {topic: list(callbacks) for topic, callbacks in self._subscribers.items()}
            now = time.monotonic()
            for topic, every in TOPICS.items():
                if topic == 'body/gesture' or now < due[topic] or topic not in subscribers:
                    continue
                due[topic] = now + every
                message = self.body.message(topic)
                for callback in subscribers[topic]:
                    callback(message)
            messages, sequence = self.body.gestures_after(sequence)
            for message in messages:
                for callback in subscribers.get('body/gesture', ()):
                    callback(message)
            self._closed.wait(PUBLISH_S)


def connect(name, timeout=3):
    """A bridge to the simulated lamp of this name, as the kit's lamp.connect(host)."""
    return Bridge(body(name))


class Client:
    """The async lamp-control SDK client, as lamp_control.Controller uses it. One asyncio task tells its events."""
    def __init__(self, body):
        self.body = body
        self.closed = False
        self._callbacks = {}
        self._task = asyncio.get_running_loop().create_task(self._tell())

    def _open(self):
        if self.closed:
            raise LampError('closed', 'the connection to the lamp closed')

    def _state(self):
        yaw, pitch, playing = self.body.pose()
        moving = bool(playing)
        return {'at': datetime.now(timezone.utc).isoformat(),
                'joints': {'yaw': {'deg': round(yaw, 2), 'counts': 2044 + round(yaw * COUNTS_PER_DEGREE), 'moving': moving},
                           'pitch': {'deg': round(pitch, 2), 'counts': 2014 - round(pitch * COUNTS_PER_DEGREE), 'moving': moving}},
                'lamp': {'light': self.body.drawn(), 'talking': self.body.talking(), 'private': False}}

    async def on(self, name, callback):
        self._open()
        self._callbacks[name] = callback
        if name == 'body.state':
            callback(self._state())

    async def body_info(self):
        self._open()
        yaw, pitch, _ = self.body.pose()
        return {'known': True, 'yaw': {'deg': yaw, 'min_deg': REACH['yaw'][0], 'max_deg': REACH['yaw'][1]},
                'pitch': {'deg': pitch, 'min_deg': REACH['pitch'][0], 'max_deg': REACH['pitch'][1]}}

    async def request(self, op, **fields):
        self._open()
        if op == 'lease.take':
            return {'ok': True, 'lease': self.body.take(self, fields.get('parts'), fields.get('for_ms'), fields.get('why'))}
        if op == 'lease.renew':
            self.body.renew(self, fields.get('lease'), fields.get('for_ms'))
            return {'ok': True}
        if op == 'lease.release':
            self.body.release(self, fields.get('lease'))
            return {'ok': True}
        if op == 'joints':
            return {'ok': True, 'to': 'body', **self.body.look(self, fields.get('lease'), fields.get('targets'),
                                                              fields.get('within_ms'))}
        raise LampError('bad_request', f'no op {op!r} on this simulated lamp')

    async def move(self, frames, step_ms, *, wait=False):
        self._open()
        motion = self.body.move(self, frames, step_ms)
        if not wait:
            return {'ok': True, 'to': 'body'}
        while (ended := self.body.ended(motion)) is None:
            await asyncio.sleep(.02)
        return dict(ended)

    async def stop(self):
        self._open()
        self.body.stop(self)
        return {'ok': True}

    async def close(self):
        if self.closed:
            return
        self.closed = True
        self._task.cancel()
        self.body.forget(self)

    async def _tell(self):
        while not self.closed:
            for lease, why in self.body.lost(self):
                if 'lease' in self._callbacks:
                    self._callbacks['lease']({'lease': lease, 'state': 'lost', 'why': why})
            if 'body.state' in self._callbacks:
                self._callbacks['body.state'](self._state())
            await asyncio.sleep(TELL_S)


async def connect_control(config):
    """The paired control link to the simulated lamp of config.name, as lamp_control.connect. Needs no SDK or pairing."""
    return Client(body(config.name))
