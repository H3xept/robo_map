"""Current Rust lampOS developer bridge, not the repository's legacy V1 OS.

Contract: autonomous-ai/lampOS lamp-voice bf3c7a1db5a1717feecdfbd28e5cbde31f01b5af,
lampOS/dev/{python/README.md,reference/{wire,services,topics}.md}.
The official kit resolves dynamic Foxglove IDs and owns light claims. No retries
of commands: a timeout can mean that an action already reached the lamp.
"""
import copy
import threading
import time

COLOURS = ('yellow', 'red', 'green', 'blue', 'cyan', 'purple', 'orange', 'pink', 'white', 'warm')
GESTURES = ('nod', 'headshake', 'greeting', 'laugh', 'shy', 'stretching')
TOPICS = {'body/joint_states': .5, 'body/limits': 15., 'body/hand': .5,
          'expression/state': .5, 'light/drawn': 3., 'body/gesture': 10., 'room/presence': 3.}


class Lamp:
    kind = 'lampos'
    can = ('lamp_gesture', 'lamp_light', 'lamp_say')
    camera = ''

    def __init__(self, config, *, clock=time.monotonic, control=None, imu=False):
        self.name, self.host = config.name, config.host
        self.config = config
        self.simulated = config.simulated        # the simulated lamp of the station (simulated/lamp.py), not the lamp
        self.clock = clock
        self.problem = 'lampOS bridge not connected'
        self._lock = threading.RLock()
        self._commands = threading.Lock()
        self._closed = threading.Event()
        self._bridge = None
        self._epoch = 0
        self._values = {}
        self._glow = None
        # lamp_control.Service when [lamp] control: agent moves, and IMU mode when the voice stick can reach the inbox
        self.control = control
        self.can = [*Lamp.can, *(['lamp_move'] if control else []), *(['imu_mode'] if control and imu else [])]

    @property
    def command_epoch(self):
        with self._lock:
            return self._epoch

    def link(self):
        with self._lock:
            return 'ok' if self._bridge is not None and not self._bridge.closed else 'lost'

    def describe(self):
        with self._lock:
            now = self.clock()
            return {'link': self.link(), 'problem': self.problem,
                    'endpoint': 'simulated lamp of the station' if self.simulated else f'ws://{self.host}:8765',
                    'control_link': self.control.describe() if self.control else {'state': 'disabled'},
                    'readback': {topic: {'value': copy.deepcopy(value), 'age_s': round(now - at, 3),
                                          'old': now - at > TOPICS[topic]}
                                 for topic, (value, at) in self._values.items()},
                    'stop_limitation': 'Bridge STOP gives back this light; accepted speech/gestures may continue. '
                                       'It is not motor-off. lamp_move and IMU mode use a separate paired body '
                                       'lease; STOP ends a lamp_move at once.'}

    def hear(self, topic, value):
        with self._lock:
            self._values[topic] = (copy.deepcopy(value), self.clock())

    def attach(self, bridge):
        with self._lock:
            self._bridge = bridge
            self._values.clear()
            self.problem = ''

    def command(self, kind, *, expected_epoch, **args):
        # Serialise physical requests, never behind the fleet lock. STOP invalidates
        # admission even while a service is waiting for its answer.
        with self._commands:
            with self._lock:
                if expected_epoch != self._epoch or self.link() != 'ok':
                    raise OSError('lampOS admission expired; nothing will be replayed')
                bridge = self._bridge
                if kind == 'lamp_gesture':
                    # wait=False sends only. Match source/name on body/gesture for
                    # readback; neither sent nor over alone proves physical arrival.
                    operation = lambda: bridge.gesture(args['gesture'], wait=False,
                                                        priority='skill', source='skill:robomap')
                elif kind == 'lamp_say':
                    operation = lambda: bridge.call('voice/say', {'text': args['text'], 'skill': 'robomap',
                                                                 'expires_in_ms': 5000}, timeout=35)
                elif kind == 'lamp_light':
                    if args['action'] == 'release':
                        glow, self._glow = self._glow, None
                        if glow:
                            glow.release()
                        return {'released': True, 'scope': 'this station light only'}
                    operation = lambda: bridge.light(args['colour'], args['level'], seconds=args['seconds'],
                                                     source='skill:robomap', priority='skill', wait=False)
                else:
                    raise ValueError('unknown lamp command')
                # Calling the kit queues the command while admission is held. Its
                # response can wait, so release this lock before waiting for I/O.
                epoch = self._epoch
            result = operation()
            with self._lock:
                if epoch != self._epoch:
                    if kind == 'lamp_light':
                        result.release()
                    raise OSError('STOP raced the request; physical outcome unknown, do not resend')
                if kind == 'lamp_light':
                    self._glow = result
                    return {'requested': True, 'shown': result.shown,
                            'note': 'Borrowed at skill priority; read light/drawn for current display.'}
            return {'response': result, 'completion': 'voice outcome' if kind == 'lamp_say' else 'not confirmed'}

    def halt(self):
        with self._lock:
            self._epoch += 1
            glow, self._glow = self._glow, None
        if glow:
            # STOP never waits for a network flush while holding Fleet.changed.
            threading.Thread(target=glow.release, daemon=True).start()
        if self.control:
            self.control.halt()

    def tick(self):
        return None

    def close(self):
        self._closed.set()
        self.halt()
        with self._lock:
            bridge, self._bridge = self._bridge, None
        if bridge:
            bridge.close()
        if self.control:
            self.control.close()


def watch(robot):
    if robot.simulated:
        # The same bridge calls, answered by the simulated lamp of this name: no kit, no network.
        from robomap.station.simulated import lamp
        address = robot.name
    else:
        try:
            import lamp
        except ImportError:
            robot.problem = 'lampOS client missing: install the project [lamp] extra (no lampOS installation needed)'
            return
        address = robot.host
    while not robot._closed.is_set():
        bridge = None
        try:
            bridge = lamp.connect(address, timeout=3)
            robot.attach(bridge)
            for topic in TOPICS:
                bridge.subscribe(topic, lambda value, name=topic: robot.hear(name, value), queue_size=1)
            while not robot._closed.wait(.1) and not bridge.closed:
                pass
        except (lamp.LampError, OSError, ValueError) as error:
            robot.problem = str(error)
        finally:
            robot.halt()
            with robot._lock:
                robot._bridge = None
                robot.problem = robot.problem or 'lampOS bridge lost; commands are never replayed'
            if bridge:
                bridge.close()
        robot._closed.wait(2)
