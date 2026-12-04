"""[미니 SMT 셀] 작업 속도 기록 (2026-12-04, 사용자 요청: 수정 전 / 후 속도, 트러블 슈팅, 최종 결과를 로그로)

    perf.mark(이름, **값)  시뮬레이션 시각과 함께 사건을 남긴다 (panel_spawn, pick_ready, station_clear, sa_panel, sb_place, rb_seat, asm_done, amr_full ...)
    perf.summary()          단계별 걸린 시간 (평균 / 최소 / 최대), 처리량
    run_scene_v4 --perf-tag 이름  : 끝날 때 docs/perf/<이름>.json 에 사건과 요약을 쓰고 docs/perf/PERF_LOG.md 에 한 줄 요약을 덧붙인다
"""
import json
import time
from pathlib import Path

import numpy as np

EVENTS = []
NOW = {"f": lambda: 0.0}
RENDER = {"want": 0}      # 렌더 요청 (헤드리스 시험은 --render-every 마다만 렌더한다. 카메라를 읽기 전에 request_render() 로 다음 스텝을 렌더하게 한다)


def request_render(steps=2):
    """카메라 판독 직전에 부른다: 다음 steps 스텝은 꼭 렌더한다"""
    RENDER["want"] = max(RENDER["want"], int(steps))


def take_render():
    if RENDER["want"] > 0:
        RENDER["want"] -= 1
        return True
    return False


def mark(name, **data):
    EVENTS.append(dict(t=round(float(NOW["f"]()), 3), ev=name, **data))


def _times(name, key=None):
    return [(e["t"], e) for e in EVENTS if e["ev"] == name]


def _stat(xs):
    xs = [float(x) for x in xs]
    if not xs:
        return None
    return dict(n=len(xs), mean=round(float(np.mean(xs)), 2), min=round(min(xs), 2), max=round(max(xs), 2))


def summary():
    out = {}
    spawn = {e["panel"]: t for t, e in _times("panel_spawn")}
    ready = {e["panel"]: t for t, e in _times("pick_ready")}
    clear = {e["panel"]: t for t, e in _times("station_clear")}
    out["spawn_to_pick_ready_s"] = _stat([ready[p] - spawn[p] for p in ready if p in spawn])
    out["pick_ready_to_clear_s"] = _stat([clear[p] - ready[p] for p in clear if p in ready])
    rs = sorted(ready.values())
    out["pick_ready_interval_s"] = _stat(np.diff(rs).tolist()) if len(rs) > 1 else None
    for name, key in (("sa_panel", "seconds"), ("sb_place", "seconds"), ("rb_seat", "seconds"), ("asm_done", "seconds")):
        out[f"{name}_s"] = _stat([e.get(key) for _, e in _times(name) if e.get(key) is not None])
    out["sa_panel_total_s"] = _stat([e.get("total") for _, e in _times("sa_panel") if e.get("total") is not None])
    out["chute_to_belt_s"] = _stat([e.get("seconds") for _, e in _times("chute_to_belt")])
    wr = {e["panel"]: t for t, e in _times("wait_ready")}
    out["cut_to_wait_ready_s"] = _stat([wr[p] - t for t, e in _times("cut_done") for p in [e["panel"]] if p in wr])
    sb = sorted(t for t, _ in _times("sb_place"))
    out["sb_boards"] = len(sb)
    out["sb_per_min"] = round(60.0 * (len(sb) - 1) / (sb[-1] - sb[0]), 1) if len(sb) > 1 and sb[-1] > sb[0] else None
    rb = sorted(t for t, _ in _times("rb_seat"))
    out["rb_boards"] = len(rb)
    out["rb_per_min"] = round(60.0 * (len(rb) - 1) / (rb[-1] - rb[0]), 1) if len(rb) > 1 and rb[-1] > rb[0] else None
    first = min(spawn.values()) if spawn else None
    full = [t for t, e in _times("amr_full")]
    out["first_spawn_to_amr_full_s"] = {e.get("amr"): round(t - first, 1) for t, e in _times("amr_full")} if first is not None else {}
    asm = [t for t, _ in _times("asm_done")]
    out["first_spawn_to_last_asm_s"] = round(max(asm) - first, 1) if asm and first is not None else None
    out["misses"] = len(_times("sb_miss"))
    return out


def write(tag, cell_dir, note=""):
    d = Path(cell_dir) / "docs" / "perf"
    d.mkdir(parents=True, exist_ok=True)
    s = summary()
    (d / f"{tag}.json").write_text(json.dumps(dict(tag=tag, note=note, wall=time.strftime("%Y-%m-%d %H:%M"), summary=s, events=EVENTS),
                                              ensure_ascii=False, indent=1), encoding="utf-8")
    log = d / "PERF_LOG.md"
    if not log.exists():
        log.write_text("# 작업 속도 기록 (시뮬레이션 초)\n\n| 시각 | 이름 | 메모 | 패널 투입~픽업 | 픽업 스테이션 1 장 | 스카라 B 1 장 (장/분) | 로봇 B 1 장 (장/분) | 조립체 1 개 | 첫 투입~마지막 조립 | 놓침 |\n|---|---|---|---|---|---|---|---|---|---|\n",
                       encoding="utf-8")

    def m(x):
        return "-" if not x else f"{x['mean']}"
    line = (f"| {time.strftime('%m-%d %H:%M')} | {tag} | {note} | {m(s['spawn_to_pick_ready_s'])} | {m(s['pick_ready_to_clear_s'])} | "
            f"{m(s['sb_place_s'])} ({s['sb_per_min']}) | {m(s['rb_seat_s'])} ({s['rb_per_min']}) | {m(s['asm_done_s'])} | {s['first_spawn_to_last_asm_s']} | {s['misses']} |\n")
    with open(log, "a", encoding="utf-8") as f:
        f.write(line)
    return s
