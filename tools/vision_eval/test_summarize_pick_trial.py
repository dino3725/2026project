"""Verify control-log arrival extraction without ROS or robot hardware."""

import json

from summarize_pick_trial import arrival_records


def test_reads_arrivals_in_order_and_ignores_other_lines(tmp_path):
    path = tmp_path / 'control.log'
    first = {'phase': 'PREGRASP', 'error_deg': [0.0, 1.0, 0.0, 0.0]}
    second = {'phase': 'PICK', 'error_deg': [0.0, 2.0, 0.0, 0.0]}
    path.write_text(
        'unrelated log\n'
        + '[INFO] ARM_ARRIVAL ' + json.dumps(first) + '\n'
        + '[INFO] ARM_ARRIVAL ' + json.dumps(second) + '\n')

    assert arrival_records(path) == [first, second]
