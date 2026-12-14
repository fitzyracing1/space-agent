import json

from space_agent.calllog import CallLog, verify_chain


def read(log):
    return [json.loads(x) for x in log.path.read_text().splitlines()]


def test_every_request_and_command_is_logged(agent, log):
    agent.handle("move to the lab and take a photo")
    evs = log.events()
    kinds = [(e["kind"], e.get("command")) for e in evs]
    assert kinds[0] == ("request", None)
    assert ("command", "undock") in kinds and ("command", "move_to") in kinds and ("command", "take_photo") in kinds
    assert all(e["service"] == "astrobee-sim" and e["caller"] == "agent:space-agent" for e in evs)


def test_log_is_jsonl_with_the_shared_event_fields(agent, log):
    agent.handle("status")
    for e in read(log):
        for k in ("seq", "ts", "method", "path", "route", "status", "ok", "kind", "outcome", "caller", "agent_id",
                  "agent_call_id", "ms", "prev_hash", "hash"):
            assert k in e


def test_rejections_are_logged_with_codes(agent, log):
    agent.handle("move to the lab at 5 m/s")
    rej = [e for e in log.events() if e["outcome"] == "rejected"]
    assert rej and rej[0]["status"] == 403 and not rej[0]["ok"] and "speed_limit" in rej[0]["reason_codes"]


def test_unknown_request_logged_as_400(agent, log):
    agent.handle("do a barrel roll")
    e = [e for e in log.events() if e["kind"] == "command"][0]
    assert e["status"] == 400 and e["outcome"] == "rejected" and "not_allowlisted" in e["reason_codes"]


def test_stop_is_logged_as_its_own_kind(agent, log):
    agent.handle("stop")
    assert any(e["kind"] == "stop" and e["outcome"] == "executed" for e in log.events())


def test_request_ids_tie_a_request_to_its_commands(agent, log):
    agent.handle("move to the lab")
    ids = {e["request_id"] for e in log.events() if e["kind"] == "command"}
    assert len(ids) == 1 and ids == {e["agent_call_id"] for e in log.events() if e["kind"] == "request"}


def test_chain_verifies_and_detects_edits(agent, log):
    agent.handle("move to the lab")
    ok, msg = log.verify()
    assert ok, msg
    lines = log.path.read_text().splitlines()
    forged = json.loads(lines[1])
    forged["message"] = "something else happened"
    lines[1] = json.dumps(forged)
    log.path.write_text("\n".join(lines) + "\n")
    ok, msg = verify_chain(log.path)
    assert not ok and "line 2" in msg


def test_chain_detects_deleted_entries(agent, log):
    agent.handle("move to the lab")
    lines = log.path.read_text().splitlines()
    del lines[1]
    log.path.write_text("\n".join(lines) + "\n")
    assert not verify_chain(log.path)[0]


def test_anchor_catches_tail_truncation(agent, log):
    agent.handle("move to the lab")
    anchor = log.anchor()
    assert verify_chain(log.path, anchor)[0]
    lines = log.path.read_text().splitlines()
    log.path.write_text("\n".join(lines[:-1]) + "\n")
    assert verify_chain(log.path)[0]              # the chain alone cannot see a cut tail...
    assert not verify_chain(log.path, anchor)[0]  # ...the external anchor does


def test_log_resumes_its_chain_after_restart(agent, log, tmp_path):
    agent.handle("status")
    again = CallLog(log.path)
    again.record(service="astrobee-sim", method="CMD", path="/astrobee/status", status=200, kind="status", outcome="executed")
    assert verify_chain(log.path)[0]


def test_log_has_no_secret_like_fields(agent, log):
    agent.handle("move to the airlock then take a photo")
    blob = log.path.read_text().lower()
    assert "token" not in blob and "password" not in blob and "secret" not in blob
