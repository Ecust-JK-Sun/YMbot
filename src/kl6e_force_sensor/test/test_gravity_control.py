"""Explicit reference requests and display epochs without a ROS context."""

from concurrent.futures import Future
import json
from types import SimpleNamespace
from unittest.mock import Mock

from kl6e_force_sensor import gravity_control as module
from kl6e_force_sensor.kl6e_force_monitor import DEFAULT_TOPICS
from kl6e_force_sensor.monitor_data import WrenchHistory, Sample


def control():
    clients = {}
    node = Mock()

    def client(kind, name):
        c = Mock()
        c.service_is_ready.return_value = True
        c.call_async.side_effect = lambda _: Future()
        clients[name.rsplit('/', 1)[-1]] = c
        return c

    node.create_client.side_effect = client
    history = WrenchHistory(DEFAULT_TOPICS)
    return module.GravityControl(node, history), clients, history


def test_reference_is_never_captured_automatically_and_old_streams_are_fenced():
    c, clients, history = control()
    c.tick()
    clients['recalibrate_bias'].call_async.assert_not_called()
    future = c.pending[1]
    future.set_result(SimpleNamespace(success=True, message=json.dumps(dict(
        instance_id='one', bias_revision=0, reference_ready=False, reference_activation_ns=0))))
    c.tick()
    assert not c.accepts_stamp(100)
    assert c.request_reference() and not c.request_reference()
    c.tick()
    clients['recalibrate_bias'].call_async.assert_called_once()
    c.pending[1].set_result(SimpleNamespace(success=True, message='reference captured'))
    c.tick()
    assert not c.accepts_stamp(200)  # Wait for the actual activation timestamp.
    for key in ('raw', 'compensated', 'base'):
        history.ingest(key, Sample(200, 200, 0., 'sensor_frame', (0.,)*6))
    c.update_state(dict(instance_id='one', bias_revision=1, reference_ready=True,
                        reference_activation_ns=200))
    assert history.latest['raw'] is not None
    assert history.latest['compensated'] is None and history.latest['base'] is None
    assert not c.accepts_stamp(200) and c.accepts_stamp(201)
    assert c.request_reference()
    assert not c.accepts_stamp(201)  # A recapture requires a NEW successful revision.
    c.update_state(dict(instance_id='restarted', bias_revision=1, reference_ready=True,
                        reference_activation_ns=300))
    assert c.accepts_stamp(301)  # Restarted nodes have their own revision counter.
    c.close()


def test_capture_timeout_is_not_retried_automatically(monkeypatch):
    now = [1.]
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])
    c, clients, _ = control()
    c.next_status = 100.
    c.tick()
    assert c.request_reference()
    c.tick()
    now[0] = 5.
    c.tick()
    assert '不会自动重试' in c.snapshot()['message']
    for _ in range(5):
        c.tick()
    clients['recalibrate_bias'].call_async.assert_called_once()
    c.close()
