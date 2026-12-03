import pytest
import mobile.trailreplay as mod

CASES = [
    ("trl_ordered_upload", (1,)),
    ("trl_pause_segment", (1,)),
    ("trl_slow_thinning", (1,)),
    ("trl_cache_evict", (1,)),
    ("trl_replay_interp", (1,)),
    ("trl_accuracy_gate", (1,)),
    ("load_trailreplay", (1,)),
    ("build_trailreplay", (1,)),
    ("render_trailreplay", (1,)),
    ("validate_trailreplay", (1,)),
    ("metrics_trailreplay", (1,)),
    ("audit_trailreplay", (1,)),
    ("fallback_trailreplay", (1,)),
    ("determinism_trailreplay", (1,)),
    ("replay_trailreplay", (1,)),
]

@pytest.mark.parametrize("fn_name,args", CASES)
def test_contract(fn_name, args):
    fn = getattr(mod, fn_name)
    assert fn(*args) is not None
