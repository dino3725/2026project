"""Check the new sweep isolates the reviewed route from regression controls."""

from arm_tracking_sweep import recognition_home_route


def test_recognition_home_trial_uses_existing_routes_as_controls():
    """Verify the actual predecessors and one isolated batch of five trials."""
    route = recognition_home_route()
    controls = []
    reviewed = []
    for index, (pose, label) in enumerate(route):
        if label == 'recognition_via_home':
            reviewed.append(tuple(name for name, _ in route[index - 2:index + 1]))
        elif label is not None:
            controls.append((route[index - 1][0], pose, label))
    assert reviewed == [('recognition', 'home', 'approach')] * 5
    assert controls == [('home', 'cargo', 'home'), ('home', 'approach', 'home'),
                        ('approach', 'cargo', 'approach')]
    assert route[-1] == ('home', None)
