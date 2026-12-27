import pytest

from jeff_behavior.parser import parse
from jeff_behavior.targets import canonical_label


@pytest.mark.parametrize('text, expected', [
    ('stop', {'action': 'stop'}),
    ('Jeff, stop!', {'action': 'stop'}),
    ('hey jeff go to the chair', {'action': 'goto', 'target': 'chair'}),
    ('drive to my backpack please', {'action': 'goto', 'target': 'backpack'}),
    ('find the cat', {'action': 'goto', 'target': 'cat'}),
    ('follow me', {'action': 'follow', 'target': 'person'}),
    ('come here', {'action': 'goto', 'target': 'person'}),
    ('explore', {'action': 'explore'}),
    ('drive around', {'action': 'explore'}),
    ('look around', {'action': 'scan'}),
    ('look left', {'action': 'look', 'pan': 30, 'tilt': 90}),
    ('look all the way right', {'action': 'look', 'pan': 180, 'tilt': 90}),
    ('turn left', {'action': 'turn', 'angle': 90}),
    ('turn right 45 degrees', {'action': 'turn', 'angle': -45}),
    ('rotate ninety degrees to the right', {'action': 'turn', 'angle': -90}),
    ('turn around', {'action': 'turn', 'angle': 180}),
    ('spin', {'action': 'turn', 'angle': 360}),
    ('drive forward', {'action': 'drive', 'distance': 0.3}),
    ('go forward 2 meters', {'action': 'drive', 'distance': 2.0}),
    ('move forward 50 cm', {'action': 'drive', 'distance': 0.5}),
    ('drive half a meter', {'action': 'drive', 'distance': 0.5}),
    ('back up', {'action': 'drive', 'distance': -0.3}),
    ('reverse 20cm', {'action': 'drive', 'distance': -0.2}),
    ('{"action": "turn", "angle": 10}', {'action': 'turn', 'angle': 10}),
])
def test_parse(text, expected):
    assert parse(text) == expected


@pytest.mark.parametrize('text', ['', 'hello there', 'what is the weather', 'good morning'])
def test_parse_ignores_chat(text):
    assert parse(text) is None


@pytest.mark.parametrize('spoken, label', [
    ('chair', 'chair'),
    ('the red chair', 'chair'),
    ('sofa', 'couch'),
    ('my phone', 'cell phone'),
    ('carrot', 'carrot'),
    ('teddy bear', 'teddy bear'),
    ('bottles', 'bottle'),
    ('me', 'person'),
    ('kitchen', None),
])
def test_canonical_label(spoken, label):
    assert canonical_label(spoken) == label
