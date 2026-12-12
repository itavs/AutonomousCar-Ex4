"""Explicit scene choices; the existing project mat remains the default."""

import copy


PROJECT_TRACKS = {
    'waveshare': {
        'name': 'Waveshare - project mat', 'environment': 'donkey-waveshare-v0',
        'description': 'Adapted dark-road oval; painted-center assessment available.',
        'painted_assessment': True,
    },
    'sweeping-oval': {
        'name': 'Sweeping Oval', 'environment': 'donkey-waveshare-v0',
        'description': 'Rounded bends and a continuous dark road.', 'painted_assessment': True,
    },
    'offset-loop': {
        'name': 'Offset Loop', 'environment': 'donkey-waveshare-v0',
        'description': 'The back straight shifts to one side.', 'painted_assessment': True,
    },
    'infield-bend': {
        'name': 'Infield Bend', 'environment': 'donkey-waveshare-v0',
        'description': 'Longer circuit with an infield chicane and a curved return.', 'painted_assessment': True,
    },
    'short-loop': {
        'name': 'Short Loop', 'environment': 'donkey-waveshare-v0',
        'description': 'A shorter back section with a tighter turn.', 'painted_assessment': True,
    },
}
TRACKS = {
    **PROJECT_TRACKS,
    'warehouse': {
        'name': 'Warehouse', 'environment': 'donkey-warehouse-v0',
        'description': 'Stock indoor scene; painted-lane compliance is not calibrated.',
        'painted_assessment': False,
    },
    'mini-monaco': {
        'name': 'MiniMonaco', 'environment': 'donkey-minimonaco-track-v0',
        'description': 'Stock circuit; painted-lane compliance is not calibrated.',
        'painted_assessment': False,
    },
}
DEFAULT_TRACK = 'waveshare'
INFIELD_LAYOUT_VERSION = 2
LEGACY_INFIELD_GEOMETRY = 'infield-bend-v1'


def format_finish(seconds):
    return '—' if seconds is None else f'{seconds:.2f} s'


def track_configuration(config, track=DEFAULT_TRACK):
    """Return a per-run configuration without touching the default JSON/player."""
    if track not in TRACKS:
        raise ValueError(f'Unknown track {track!r}; choose: {", ".join(TRACKS)}')
    result = copy.deepcopy(config)
    result['environment'] = TRACKS[track]['environment']
    if track in PROJECT_TRACKS and track != DEFAULT_TRACK:
        result['project_layout'] = track
    if track == 'infield-bend':
        result['project_layout_version'] = INFIELD_LAYOUT_VERSION
    return result


def choose_track(input_fn=input):
    for index, (key, track) in enumerate(PROJECT_TRACKS.items(), 1):
        print(f'{index}. {track["name"]} ({key}) - {track["description"]}')
    answer = input_fn('Choose a track number [1]: ').strip() or '1'
    if answer not in {str(i) for i in range(1, len(PROJECT_TRACKS)+1)}:
        raise ValueError('Choose one of the displayed track numbers.')
    return list(PROJECT_TRACKS)[int(answer)-1]
