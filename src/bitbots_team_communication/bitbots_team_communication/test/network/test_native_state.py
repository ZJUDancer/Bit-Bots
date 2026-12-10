"""A native simulator never borrows a made-up GameController message budget."""

import json

import pytest
from bitbots_team_communication.native_state import NativeStateGate


def test_native_penalty_permission_expires_and_recovers(monkeypatch):
    now = [1.0]
    monkeypatch.setattr("bitbots_team_communication.native_state.time.monotonic", lambda: now[0])
    gate = NativeStateGate(1.0)
    assert not gate.allowed()
    gate.update(json.dumps({"valid": True, "penalized": False}))
    assert gate.allowed()
    now[0] = 3.0
    assert not gate.allowed()
    gate.update(json.dumps({"valid": True, "penalized": True}))
    assert not gate.allowed()
    gate.update(json.dumps({"valid": True, "penalized": False}))
    assert gate.allowed()
    gate.update(json.dumps({"valid": False}))
    assert not gate.allowed()


@pytest.mark.parametrize("text", ['{"valid":true}', '{"valid":true,"penalized":0}', "broken"])
def test_malformed_updates_revoke_existing_permission(text):
    gate = NativeStateGate(1.0)
    gate.update(json.dumps({"valid": True, "penalized": False}))
    with pytest.raises(ValueError):
        gate.update(text)
    assert not gate.allowed()


@pytest.mark.parametrize("timeout", [0.0, -1.0, float("nan"), float("inf")])
def test_invalid_timeout_is_not_an_unlimited_budget(timeout):
    with pytest.raises(ValueError):
        NativeStateGate(timeout)
