"""e2e 도구 자체 시험 (영상·모델 없이 빠르게):  python -m pytest -q e2e"""
import csv
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import run_e2e as r  # noqa: E402
from e2e_report import report  # noqa: E402

TABLE = json.load(open(r.EVENTS_JSON, encoding="utf-8"))


def test_entrap_scenario_keeps_beam_and_departure():
    sc = r.build_scenario("cam03_leash_drag", TABLE, beam_noise=True)
    assert sc["t_move"] == 2.0 and sc["beams"] == [(4.5, "top", 0.1)] and not sc["beam_noise"]
    assert r.label_of("cam03_leash_drag") == "entrap" and r.category_of("cam03_leash_drag") == "leash"


def test_normal_noise_departs_in_closed_interval_and_cuts_at_door_open():
    sc = r.build_scenario("normal_ride_002", TABLE, beam_noise=True)
    # 문: closed 0 → open 0.1 → closing 2.4 → closed 3.4 → open 4.9  ⇒ 3.4 + 0.3 출발, 4.9 에서 끝
    assert sc["t_move"] == 3.7 and sc["t_cut"] == 4.9
    assert sc["beams"] == [(4.0, "beam", 0.1)] and sc["beam_noise"]


def test_normal_without_closed_interval_gets_no_noise():
    sc = r.build_scenario("normal_crowd_002", TABLE, beam_noise=True)
    assert sc["t_move"] is None and sc["beams"] == []


def test_trip_end_added_only_without_esp32():
    sc = r.build_scenario("cam03_leash_drag", TABLE, beam_noise=False, trip_s=8.0)
    assert [10.0, "car", "stopped"] not in sc["events"] and sc["t_cut"] == 10.0
    assert r.build_scenario("cam03_leash_drag", TABLE, beam_noise=False)["t_cut"] is None


def test_presser_selects_then_executes():
    class P(r.Presser):
        def __init__(self):
            self.log = []

        def pulse(self, which):
            self.log.append(which)
    p = P()
    p.press_to(3, 1, r.now())               # 1 → 3: select 2 번
    import time
    time.sleep(0.2)
    assert p.log == ["select"] * 2 + ["execute"]
    p2 = P()
    p2.press_to(1, 3, r.now())              # 3 → 1: 한 번 (펌웨어 MAX_FLOOR 3: 3 다음 1)
    time.sleep(0.1)
    assert p2.log == ["select", "execute"]


def test_beam_udp_receives_sensor_events():
    from door_common.messages import DeviceEvent
    from door_common.transport import UdpPublisher
    b = r.BeamUdp(port=56011)
    pub = UdpPublisher("127.0.0.1", 56011)
    t = r.now()
    pub.publish(DeviceEvent(t, "beam", "broken"))
    pub.publish(DeviceEvent(t + 0.1, "beam", "unbroken"))
    import time
    time.sleep(0.05)
    got = b.poll()
    assert [v for _, _, v in got] == ["broken", "unbroken"] and got[0][0] == t


def test_report_counts(tmp_path):
    rows = [{"video": "leash_entrap_001", "category": "leash", "label": "entrap", "outcome": "TP", "danger": "1",
             "slow": "1", "detect_delay_s": "1.5", "danger_decision_ms": "60", "st_tx_ms": "1", "esp_stop_rtt_ms": "8",
             "e2e_stop_ms": "70", "danger_cause": "frame"},
            {"video": "normal_ride_001", "category": "normal", "label": "normal", "outcome": "FP", "danger": "1",
             "slow": "1", "vision_warn_s": "0"},
            {"video": "normal_ride_002", "category": "normal", "label": "normal", "outcome": "TN", "danger": "0",
             "slow": "1", "vision_warn_s": "0.5"}]
    with open(tmp_path / "results.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=sorted({k for x in rows for k in x}))
        w.writeheader()
        w.writerows(rows)
    text = report([str(tmp_path)])
    assert "재현율(끼임을 잡은 비율): 100.0% (1/1)" in text
    assert "특이도(정상을 정상으로 둔 비율): 50.0% (1/2)" in text
    assert "| ①+②+③ 입력 → 정지 확인 | 1 | 70.0 |" in text


def test_far_floor_on_3_floor_kit():
    assert [r.far_floor(c, 3) for c in (1, 2, 3)] == [3, 3, 1]


def test_sched_apply_affinity_and_nice_in_thread():
    import threading
    import e2e_sched
    out = {}

    def run():
        out["s"] = e2e_sched.apply(0, cpus=[0], nice=5)
        out["d"] = e2e_sched.describe(0)
    t = threading.Thread(target=run)
    t.start()
    t.join()
    assert "cpu0" in out["s"] and "nice+5" in out["s"] and "cpu0" in out["d"]


def test_compare_table(tmp_path):
    from e2e_report import compare
    dirs = {}
    for arch, ms in (("mono", "7.5"), ("split", "0.2")):
        d = tmp_path / arch
        d.mkdir()
        with open(d / "results.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=["video", "outcome", "beam_to_st_ms"])
            w.writeheader()
            w.writerow({"video": "x", "outcome": "TP", "beam_to_st_ms": ms})
        dirs[arch] = [str(d)]
    text = compare(dirs)
    assert "| 빔 끊김 → st=warning 송신 | 7.50 / 7.50 / 7.50 | 0.20 / 0.20 / 0.20 |" in text


def test_show_subtitles_merge_and_reset():
    import e2e_show as S
    evs = [(4.05, "departed", "x"), (4.5, "state", "MONITORING->SLOW_OBSERVE|beam"),
           (5.0, "state", "SLOW_OBSERVE->DANGER_MOVING|beam,vision"), (5.01, "esp32_rx", "car=stopped"),
           (7.0, "esp32_rx", "door=open"), (9.0, "state", "DANGER_MOVING->DOOR_OPEN|operator_reset")]
    srt = S.srt_lines(evs, 4.0, 10.0)
    assert "빔 끊김 → 감속 (빔)" in srt
    assert "끼임 확인 → 긴급 정지 (빔, 비전 확인) · 카 정지" in srt
    assert "관리자 리셋" in srt and srt.count("문 열림") == 1
    assert srt.startswith("1\n00:00:00,050 --> ")
