"""The facts a workspace is generated from; roles live in recipes, not here."""
from dataclasses import dataclass

# Words shared sources use for the robot instead of branching on it. Tool names are the
# backend's MCP tools (services/backends.py); keep them in sync with the backend.
ROBOT_FACTS = {
        'wuji': {'name': 'Wuji Hand 2', 'status': 'wuji_status', 'observe': 'wuji_observe',
             'move': 'wuji_move_joints', 'move_joints': 'wuji_move_joints', 'gripper': None, 'pixel': None,
             'tools': ('wuji_status', 'wuji_observe', 'wuji_move_joints', 'wuji_check', 'wuji_stream', 'wuji_hold'),
             # Tools that never move anything: the only robot tools subagents get.
             'read_tools': ('wuji_status', 'wuji_observe', 'wuji_check', 'wuji_stream'),
             # Camera names come from the backend option `cameras`; examples/wuji.json uses these.
             'overview_camera': 'front', 'overview': 'front camera', 'cameras': ('front', 'side'),
             'body': 'dexterous hand** (five fingers, 20 joints, fixed in place: it does not move through the '
                     'room) watched by two colour cameras',
             'neutral': 'every finger at the `open` preset (`wuji_move_joints` with `fingers: {"thumb": {"preset": '
                        '"open"}, ...}` for all five)',
             'motion_example': 'ctx.value("wuji_move_joints", joints={"index_S1": 0.6})',
             'grasp_example': 'ctx.value("wuji_move_joints", fingers={"index": {"positions": [s1, s2, s3, s4]}}, '
                              'stop_on_contact=True)',
             'stream': 'wuji_stream', 'look_around': None, 'model_dir': None, 'model_note': None,
             'first_reads': (
                 ('robot-interface', 'what each thumb and finger joint does, the limits the backend enforces, how '
                                     'contact shows in the replies (`contact`, `in_contact`, effort), and what a '
                                     'refusal, a stop or a fault means'),
             ),
             'safety': (
                 '**A fault switches the joints off.** If a reply or `wuji_status` shows `joint_errors` or a '
                 '`safety.fault`, the session is disarmed and the fingers have gone limp (a held object drops). Make '
                 'no motion and plan no recovery on your own: call `request_operator` (kind `help`) with what you '
                 'saw and the last command, and wait. After the operator arms again, call `wuji_status` and '
                 '`wuji_observe` first.',
                 '**Grip force comes from pressing, and the effort limit caps it.** A finger listed in `in_contact` '
                 'is already pressing on something. To grip firmer, move it at most 0.1 rad further and check '
                 '`effort_a`; never keep commanding further into an object. A finger that stopped short without '
                 '`stop_on_contact` was re-targeted where it is: do not resend that target.',
                 '**Small steps near objects and between fingers.** The thumb crosses the palm and can hit the '
                 'other fingers: check unfamiliar thumb poses with `wuji_check` and a picture before moving, and '
                 'move at most 0.3 rad per joint per call near an object, observing between calls.',
                 '**Opening drops what the hand holds.** `wuji_hold` with `release`, or opening the fingers, lets '
                 'go of the object: do it only where the object can safely fall or be taken by the operator.',
             )},
    'mock': {'name': 'mock robot', 'status': 'status', 'observe': 'mock_observe', 'move': 'mock_move',
             'gripper': 'mock_move', 'pixel': 'mock_observe', 'tools': ('mock_observe', 'mock_move'),
             'overview_camera': 'none', 'overview': 'no camera', 'cameras': (),
             'body': 'arm** (simulated)', 'move_joints': 'mock_move', 'neutral': 'the mock at rest',
             'motion_example': 'ctx.value("mock_move", position=[x, y, z])', 'grasp_example': None,
             'stream': None, 'look_around': None, 'safety': (), 'first_reads': (), 'model_dir': None, 'read_tools': ('mock_observe',),
             'model_note': None},
}
CLIS = ('claude',)


@dataclass(frozen=True)
class Setup:
    robot: str = 'wuji'
    task: str | None = None
    cli: str = 'claude'
    observation_profile: str = 'rgbd'
    subagents: int = 0
    gemini: bool = True

    def __post_init__(self):
        if self.robot not in ROBOT_FACTS:
            raise ValueError(f'Unknown robot {self.robot!r}')
        if self.cli not in CLIS:
            raise ValueError('Unknown agent CLI')
        if self.observation_profile not in ('rgbd', 'rgb-only'):
            raise ValueError('Unknown observation profile')

    @classmethod
    def from_config(cls, config, *, gemini=True):
        return cls(config.robot, config.task, 'claude', config.observation_profile, config.subagents, gemini)

    @property
    def camera_geometry(self):
        return self.observation_profile == 'rgbd'

    @property
    def tools(self):
        """Every MCP tool the session exposes, sorted."""
        return tuple(sorted({'status', 'request_operator', 'skill_library_merge', *ROBOT_FACTS[self.robot]['tools'],
                             *(('gemini_generate',) if self.gemini else ())}))

    def axes(self):
        """Which skill layers a workspace takes: the robot it controls and how it perceives."""
        return {'robot': self.robot, 'perception': 'depth' if self.camera_geometry else 'rgb-only'}

    def context(self):
        """Template variables: facts only, named for readability in the sources."""
        return {
            'agent_cli': self.cli,
            'task': self.task,
            'observation_profile': self.observation_profile,
            'camera_geometry': self.camera_geometry,
            'subagent_cap': self.subagents,
            'gemini': self.gemini,
            'robot': ROBOT_FACTS[self.robot],
        }
