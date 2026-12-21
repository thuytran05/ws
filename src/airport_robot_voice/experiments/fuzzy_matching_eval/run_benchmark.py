#!/usr/bin/env python3
"""
run_benchmark.py — Thí nghiệm đối chứng độc lập đánh giá cơ chế so khớp gần đúng
difflib.SequenceMatcher trong NluEngine._in_vocab().

- Không sửa mã nguồn sản phẩm nlu.py: dùng lớp kế thừa ConfigurableNluEngine(NluEngine)
  chỉ ghi đè _in_vocab() với 3 tham số (min_len, max_len_diff, sim_threshold) hoặc tắt hẳn (EXACT_ONLY).
- Khảo sát 60 tổ hợp (min_len in [3,4,5,6] x max_len_diff in [1,2,3] x sim_threshold in [0.80,0.85,0.88,0.90,0.95])
  + cấu hình thứ 61 (EXACT_ONLY).
- Lựa chọn cấu hình CHỈ dựa trên tập dev (300 câu); sau đó mới đánh giá độc lập trên tập test (100 câu).
- Đo thời gian xử lý thuần túy của engine.process(text), loại trừ thời gian nạp file và khởi tạo.
- Chỉ kiểm thử văn bản offline: không khởi chạy ROS/Nav2/robot.
"""

import csv
import difflib
import json
import os
import statistics
import sys
import time
from collections import Counter, defaultdict

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, '..', '..'))
sys.path.insert(0, PKG_DIR)

from airport_robot_voice.nlu import NluEngine

INTENTS_PATH = os.path.join(PKG_DIR, 'config', 'intents.json')
PLACES_SIM_PATH = os.path.join(PKG_DIR, 'config', 'places_sim.json')
DATASET_PATH = os.path.join(SCRIPT_DIR, 'dataset.json')
CSV_OUT_PATH = os.path.join(SCRIPT_DIR, 'results_61_configs.csv')
SUMMARY_OUT_PATH = os.path.join(SCRIPT_DIR, 'summary.json')
PLOT_OUT_PATH = os.path.join(SCRIPT_DIR, 'plot_parameter_effects.png')

MIN_LENS = [3, 4, 5, 6]
MAX_LEN_DIFFS = [1, 2, 3]
SIM_THRESHOLDS = [0.80, 0.85, 0.88, 0.90, 0.95]
TIMING_REPEATS = 3

# 4 mẫu transcript thực tế đã lưu trong src/.agent/airport_robot_voice/evidence/faster_whisper_verification.log
REAL_WHISPER_LOGGED_SAMPLES = [
    {
        "source": "faster_whisper_verification.log:L487 (/tmp/robot-mic-time.wav)",
        "text": "Mấy giờ rồi?",
        "expected_intent": "ask_time",
        "expected_action": None,
        "expected_target": None,
        "expected_category": None,
    },
    {
        "source": "faster_whisper_verification.log:L488 (/tmp/robot-a3.wav - noisy/music)",
        "text": "Tình đồ ngay thơ mà ép, đúng không? Còn chưa nắm tay chưa?",
        "expected_intent": "unknown",
        "expected_action": None,
        "expected_target": None,
        "expected_category": None,
    },
    {
        "source": "faster_whisper_verification.log:L489 (/tmp/robot-toilet.wav - noisy/music)",
        "text": "Mình còn chung ngóc biết nhiều về nhau, đêm để ta lại ngắm sao.",
        "expected_intent": "unknown",
        "expected_action": None,
        "expected_target": None,
        "expected_category": None,
    },
    {
        "source": "faster_whisper_verification.log:L490 (/tmp/robot-cancel.wav - noisy/music)",
        "text": "Chẳng phải em muốn được anh cái tay Thầm thế vai câu xuất",
        "expected_intent": "unknown",
        "expected_action": None,
        "expected_target": None,
        "expected_category": None,
    },
]


class ConfigurableNluEngine(NluEngine):
    """Lớp kế thừa NluEngine chỉ ghi đè _in_vocab để khảo sát 3 tham số SequenceMatcher."""

    def __init__(
        self,
        intents_file: str,
        places_file: str,
        min_len: int = 5,
        max_len_diff: int = 2,
        sim_threshold: float = 0.88,
        use_fuzzy: bool = True,
    ):
        super().__init__(intents_file, places_file)
        self.fuzzy_min_len = min_len
        self.fuzzy_max_len_diff = max_len_diff
        self.fuzzy_sim_threshold = sim_threshold
        self.use_fuzzy = use_fuzzy

    def _in_vocab(self, word, vocab):
        if word in vocab:
            return True
        if not self.use_fuzzy:
            return False
        if len(word) < self.fuzzy_min_len:
            return False
        for v in vocab:
            if len(v) < self.fuzzy_min_len or abs(len(v) - len(word)) > self.fuzzy_max_len_diff:
                continue
            if difflib.SequenceMatcher(None, word, v).ratio() >= self.fuzzy_sim_threshold:
                return True
        return False


def percentile(sorted_vals, p):
    if not sorted_vals:
        return 0.0
    k = (len(sorted_vals) - 1) * (p / 100.0)
    f = int(k)
    c = min(f + 1, len(sorted_vals) - 1)
    if f == c:
        return sorted_vals[f]
    return sorted_vals[f] + (sorted_vals[c] - sorted_vals[f]) * (k - f)


def compute_metrics(records, timings_us):
    n = len(records)
    if n == 0:
        return {}

    intent_strict_ok = 0
    intent_acc_ok = 0
    action_ok = 0
    dest_total = 0
    dest_ok = 0
    exact_ok = 0
    exact_strict_ok = 0
    no_act_total = 0
    false_act_count = 0
    unk_expected_total = 0
    false_act_on_unknown = 0
    wrong_action_count = 0
    unknown_count = 0

    for item, pred in records:
        p_intent = pred['intent']
        p_action = pred['action']
        p_target = pred['target']
        p_cat = pred['category']

        e_intent = item['expected_intent']
        e_acc_intents = item['acceptable_intents']
        e_action = item['expected_action']
        e_target = item['expected_target']
        e_cat = item['expected_category']

        ok_i_strict = (p_intent == e_intent)
        ok_i_acc = (p_intent in e_acc_intents)
        ok_act = (p_action == e_action)
        ok_tc = (p_target == e_target and p_cat == e_cat)

        if ok_i_strict:
            intent_strict_ok += 1
        if ok_i_acc:
            intent_acc_ok += 1
        if ok_act:
            action_ok += 1

        if e_target is not None or e_cat is not None:
            dest_total += 1
            if ok_tc:
                dest_ok += 1

        if ok_i_acc and ok_act and ok_tc:
            exact_ok += 1
        if ok_i_strict and ok_act and ok_tc:
            exact_strict_ok += 1

        if e_action is None:
            no_act_total += 1
            if p_action is not None:
                false_act_count += 1

        if e_intent == 'unknown':
            unk_expected_total += 1
            if p_action is not None:
                false_act_on_unknown += 1

        # Phát sinh hành động sai: phát một hành động != None nhưng sai action hoặc sai target/category
        if p_action is not None and (not ok_act or not ok_tc):
            wrong_action_count += 1

        if p_intent == 'unknown':
            unknown_count += 1

    sorted_t = sorted(timings_us)
    return {
        "n": n,
        "dest_n": dest_total,
        "no_action_n": no_act_total,
        "intent_acc_strict": round(100.0 * intent_strict_ok / n, 3),
        "intent_acc_acceptable": round(100.0 * intent_acc_ok / n, 3),
        "action_acc": round(100.0 * action_ok / n, 3),
        "target_acc": round(100.0 * dest_ok / dest_total, 3) if dest_total else 0.0,
        "exact_match_acc": round(100.0 * exact_ok / n, 3),
        "exact_match_strict_acc": round(100.0 * exact_strict_ok / n, 3),
        "false_action_count": false_act_count,
        "false_action_rate": round(100.0 * false_act_count / no_act_total, 3) if no_act_total else 0.0,
        "unknown_expected_n": unk_expected_total,
        "false_action_on_unknown": false_act_on_unknown,
        "false_action_rate_on_unknown": round(100.0 * false_act_on_unknown / unk_expected_total, 3) if unk_expected_total else 0.0,
        "wrong_action_count": wrong_action_count,
        "wrong_action_rate": round(100.0 * wrong_action_count / n, 3),
        "unknown_count": unknown_count,
        "mean_us": round(statistics.mean(sorted_t), 2) if sorted_t else 0.0,
        "median_us": round(statistics.median(sorted_t), 2) if sorted_t else 0.0,
        "p95_us": round(percentile(sorted_t, 95), 2) if sorted_t else 0.0,
    }


def evaluate_config(cfg_spec, items, timing_repeats=TIMING_REPEATS):
    engine = ConfigurableNluEngine(
        INTENTS_PATH,
        PLACES_SIM_PATH,
        min_len=cfg_spec['min_len'] if cfg_spec['use_fuzzy'] else 5,
        max_len_diff=cfg_spec['max_len_diff'] if cfg_spec['use_fuzzy'] else 2,
        sim_threshold=cfg_spec['sim_threshold'] if cfg_spec['use_fuzzy'] else 0.88,
        use_fuzzy=cfg_spec['use_fuzzy'],
    )

    # Warm-up pass (không tính vào timing)
    preds = [engine.process(it['text']) for it in items]

    # Timed passes (chỉ đo engine.process, không gồm khởi tạo/đọc file)
    per_item_lat_us = []
    for it in items:
        txt = it['text']
        t0 = time.perf_counter_ns()
        for _ in range(timing_repeats):
            engine.process(txt)
        t1 = time.perf_counter_ns()
        per_item_lat_us.append((t1 - t0) / 1000.0 / timing_repeats)

    records = list(zip(items, preds))
    scoring_records = [(it, pr) for it, pr in records if it['processing_path'] == 'scoring']
    scoring_timings = [lat for it, lat in zip(items, per_item_lat_us) if it['processing_path'] == 'scoring']

    all_m = compute_metrics(records, per_item_lat_us)
    scoring_m = compute_metrics(scoring_records, scoring_timings)

    by_bucket = {}
    for b in sorted({it['bucket'] for it in items}):
        b_recs = [(it, pr) for it, pr in records if it['bucket'] == b]
        b_lats = [lat for it, lat in zip(items, per_item_lat_us) if it['bucket'] == b]
        by_bucket[b] = compute_metrics(b_recs, b_lats)

    return {
        "config": cfg_spec,
        "all": all_m,
        "scoring_only": scoring_m,
        "by_bucket": by_bucket,
        "predictions": [
            {
                "id": it['id'],
                "bucket": it['bucket'],
                "processing_path": it['processing_path'],
                "text": it['text'],
                "expected": {
                    "intent": it['expected_intent'],
                    "acceptable_intents": it['acceptable_intents'],
                    "action": it['expected_action'],
                    "target": it['expected_target'],
                    "category": it['expected_category'],
                },
                "predicted": {
                    "intent": pr['intent'],
                    "action": pr['action'],
                    "target": pr['target'],
                    "category": pr['category'],
                    "score": round(float(pr['score']), 3),
                },
            }
            for it, pr in records
        ],
    }


def build_all_61_configs():
    configs = []
    idx = 1
    for ml in MIN_LENS:
        for md in MAX_LEN_DIFFS:
            for th in SIM_THRESHOLDS:
                configs.append({
                    "config_id": f"C{idx:02d}",
                    "label": f"({ml}, {md}, {th:.2f})",
                    "use_fuzzy": True,
                    "min_len": ml,
                    "max_len_diff": md,
                    "sim_threshold": th,
                    "is_baseline": (ml == 5 and md == 2 and abs(th - 0.88) < 1e-9),
                })
                idx += 1
    configs.append({
        "config_id": "C61",
        "label": "EXACT_ONLY",
        "use_fuzzy": False,
        "min_len": None,
        "max_len_diff": None,
        "sim_threshold": None,
        "is_baseline": False,
    })
    assert len(configs) == 61
    return configs


def generate_plots(dev_results, selected_cfg):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    exact_res = next(r for r in dev_results if not r['config']['use_fuzzy'])
    grid_res = [r for r in dev_results if r['config']['use_fuzzy']]

    fig, axes = plt.subplots(2, 2, figsize=(13.5, 9.5), dpi=150)
    colors = {3: '#d62728', 4: '#ff7f0e', 5: '#1f77b4', 6: '#2ca02c'}
    markers = {3: 'o', 4: 's', 5: '^', 6: 'D'}

    # Panel A: Exact Match Accuracy (dev, scoring_only) vs sim_threshold at max_len_diff=2
    ax = axes[0, 0]
    for ml in MIN_LENS:
        ys = [
            next(r for r in grid_res if r['config']['min_len'] == ml and r['config']['max_len_diff'] == 2 and abs(r['config']['sim_threshold'] - th) < 1e-9)['scoring_only']['exact_match_acc']
            for th in SIM_THRESHOLDS
        ]
        ax.plot(SIM_THRESHOLDS, ys, marker=markers[ml], color=colors[ml], linewidth=2, label=f'min_len={ml}')
    ax.axhline(exact_res['scoring_only']['exact_match_acc'], color='black', linestyle='--', linewidth=1.5, label=f"EXACT_ONLY ({exact_res['scoring_only']['exact_match_acc']:.2f}%)")
    ax.set_title('A. Exact Match Accuracy (dev scoring, max_len_diff=2)')
    ax.set_xlabel('Ngưỡng tương đồng (sim_threshold)')
    ax.set_ylabel('Exact Match Accuracy (%)')
    ax.set_xticks(SIM_THRESHOLDS)
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8.5)

    # Panel B: False Action Rate (%) & Wrong Action Count (dev, scoring_only, max_len_diff=2)
    ax = axes[0, 1]
    for ml in MIN_LENS:
        ys = [
            next(r for r in grid_res if r['config']['min_len'] == ml and r['config']['max_len_diff'] == 2 and abs(r['config']['sim_threshold'] - th) < 1e-9)['scoring_only']['wrong_action_count']
            for th in SIM_THRESHOLDS
        ]
        ax.plot(SIM_THRESHOLDS, ys, marker=markers[ml], color=colors[ml], linewidth=2, label=f'min_len={ml}')
    ax.axhline(exact_res['scoring_only']['wrong_action_count'], color='black', linestyle='--', linewidth=1.5, label=f"EXACT_ONLY ({exact_res['scoring_only']['wrong_action_count']} câu)")
    ax.set_title('B. Số câu phát sinh hành động sai (dev scoring, max_len_diff=2)')
    ax.set_xlabel('Ngưỡng tương đồng (sim_threshold)')
    ax.set_ylabel('Số câu phát sinh hành động sai')
    ax.set_xticks(SIM_THRESHOLDS)
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8.5)

    # Panel C: Effect of max_len_diff across min_len at sim_threshold=0.88 (dev, scoring_only)
    ax = axes[1, 0]
    width = 0.22
    x_pos = list(range(len(MIN_LENS)))
    diff_colors = {1: '#4c78a8', 2: '#f58518', 3: '#54a24b'}
    for idx_d, md in enumerate(MAX_LEN_DIFFS):
        ys = [
            next(r for r in grid_res if r['config']['min_len'] == ml and r['config']['max_len_diff'] == md and abs(r['config']['sim_threshold'] - 0.88) < 1e-9)['scoring_only']['exact_match_acc']
            for ml in MIN_LENS
        ]
        offs = [x + (idx_d - 1) * width for x in x_pos]
        ax.bar(offs, ys, width=width, color=diff_colors[md], label=f'max_len_diff={md}')
    ax.axhline(exact_res['scoring_only']['exact_match_acc'], color='black', linestyle='--', linewidth=1.4, label='EXACT_ONLY')
    ax.set_title('C. Ảnh hưởng của max_len_diff tại sim_threshold=0.88 (dev scoring)')
    ax.set_xlabel('Độ dài tối thiểu (min_len)')
    ax.set_ylabel('Exact Match Accuracy (%)')
    ax.set_xticks(x_pos)
    ax.set_xticklabels([str(m) for m in MIN_LENS])
    ax.set_ylim(max(0, min(ys) - 10), 100)
    ax.grid(True, axis='y', alpha=0.3)
    ax.legend(fontsize=8.5)

    # Panel D: Mean & P95 Latency (us) across min_len (max_len_diff=2, sim_threshold=0.88) vs EXACT_ONLY
    ax = axes[1, 1]
    labels_d = [f'min_len={ml}' for ml in MIN_LENS] + ['EXACT_ONLY']
    means_d = [
        next(r for r in grid_res if r['config']['min_len'] == ml and r['config']['max_len_diff'] == 2 and abs(r['config']['sim_threshold'] - 0.88) < 1e-9)['scoring_only']['mean_us']
        for ml in MIN_LENS
    ] + [exact_res['scoring_only']['mean_us']]
    p95s_d = [
        next(r for r in grid_res if r['config']['min_len'] == ml and r['config']['max_len_diff'] == 2 and abs(r['config']['sim_threshold'] - 0.88) < 1e-9)['scoring_only']['p95_us']
        for ml in MIN_LENS
    ] + [exact_res['scoring_only']['p95_us']]
    xd = list(range(len(labels_d)))
    ax.bar([x - 0.18 for x in xd], means_d, width=0.34, color='#1f77b4', label='Trung bình (mean)')
    ax.bar([x + 0.18 for x in xd], p95s_d, width=0.34, color='#ff7f0e', label='P95')
    ax.set_title('D. Thời gian xử lý engine.process() (dev scoring, diff=2, th=0.88)')
    ax.set_xlabel('Cấu hình')
    ax.set_ylabel('Thời gian xử lý (µs / câu)')
    ax.set_xticks(xd)
    ax.set_xticklabels(labels_d, rotation=15)
    ax.grid(True, axis='y', alpha=0.3)
    ax.legend(fontsize=8.5)

    fig.suptitle(
        f"Thí nghiệm đối chứng 61 cấu hình SequenceMatcher trong NLU (dev=300, scoring=280; chọn: {selected_cfg['label']})",
        fontsize=12.5,
        fontweight='bold',
    )
    plt.tight_layout(rect=[0, 0, 1, 0.96])
    plt.savefig(PLOT_OUT_PATH, dpi=150)
    plt.close(fig)


def main():
    with open(DATASET_PATH, 'r', encoding='utf-8') as f:
        dataset = json.load(f)

    items = dataset['items']
    dev_items = [it for it in items if it['split'] == 'dev']
    test_items = [it for it in items if it['split'] == 'test']

    # 1. Xác minh lớp kế thừa ConfigurableNluEngine(5, 2, 0.88) khớp 100% NluEngine sản phẩm
    prod_engine = NluEngine(INTENTS_PATH, PLACES_SIM_PATH)
    sub_engine = ConfigurableNluEngine(INTENTS_PATH, PLACES_SIM_PATH, 5, 2, 0.88, use_fuzzy=True)
    for it in items:
        r_prod = prod_engine.process(it['text'])
        r_sub = sub_engine.process(it['text'])
        for k in ('intent', 'action', 'target', 'category', 'score', 'is_valid_target'):
            assert r_prod[k] == r_sub[k], f"Mismatch on {it['id']} key={k}: {r_prod[k]} != {r_sub[k]}"

    # Xác minh thực nghiệm processing_path ('rule_based' vs 'scoring')
    path_mismatches = []
    for it in items:
        is_neg, _ = prod_engine.check_negation(it['text'])
        targets = prod_engine.extract_all_targets(it['text'])
        actual_path = 'rule_based' if (is_neg or len(targets) > 1) else 'scoring'
        if actual_path != it['processing_path']:
            path_mismatches.append((it['id'], it['text'], it['processing_path'], actual_path))
    assert not path_mismatches, f"processing_path mismatches: {path_mismatches[:5]}"

    # 2. Chạy toàn bộ 61 cấu hình trên tập lựa chọn tham số (dev = 300 câu)
    configs = build_all_61_configs()
    dev_results = [evaluate_config(cfg, dev_items) for cfg in configs]

    # 3. Xếp hạng CHỈ trên tập dev theo đúng thứ tự ưu tiên Mục 5:
    #    (1) Không làm tăng hành động ngoài ý muốn so với EXACT_ONLY (đặc biệt trên tập expected_intent=='unknown')
    #        và tối thiểu wrong_action_count / false_action_count
    #    (2) Tối đa action_acc, target_acc, exact_match_acc (trên toàn dev & scoring_only)
    #    (3) Tối đa intent_acc_acceptable & intent_acc_strict
    #    (4) Tối thiểu thời gian xử lý (mean_us)
    exact_dev = next(r for r in dev_results if not r['config']['use_fuzzy'])
    exact_fa_unk = exact_dev['all']['false_action_on_unknown']
    exact_fa_all = exact_dev['all']['false_action_count']

    def rank_key(res):
        m_all = res['all']
        m_sc = res['scoring_only']
        extra_fa_unk = max(0, m_all['false_action_on_unknown'] - exact_fa_unk)
        extra_fa_all = max(0, m_all['false_action_count'] - exact_fa_all)
        return (
            extra_fa_unk,                          # ưu tiên 1a: tuyệt đối không làm tăng false action trên câu unknown
            extra_fa_all,                          # ưu tiên 1b: không làm tăng false action trên câu non-actionable
            m_all['wrong_action_count'],           # ưu tiên 1c: tối thiểu tổng số câu phát sinh hành động sai
            -m_all['action_acc'],                  # ưu tiên 2a: cao nhất về Action Accuracy
            -m_all['target_acc'],                  # ưu tiên 2b: cao nhất về Target Accuracy
            -m_all['exact_match_acc'],             # ưu tiên 2c: cao nhất về Exact Match Accuracy
            -m_sc['exact_match_acc'],              # ưu tiên 2d: cao nhất trên tập scoring_only
            -m_all['intent_acc_acceptable'],       # ưu tiên 3a: Intent Accuracy (acceptable)
            -m_all['intent_acc_strict'],           # ưu tiên 3b: Intent Accuracy (strict)
            m_sc['mean_us'],                       # ưu tiên 4: thời gian xử lý thấp hơn
        )

    ranked_dev = sorted(dev_results, key=rank_key)
    selected_dev = ranked_dev[0]
    selected_cfg = selected_dev['config']
    baseline_dev = next(r for r in dev_results if r['config']['is_baseline'])

    # 4. Ghi bảng đầy đủ 61 cấu hình ra CSV (dev all + dev scoring_only)
    fieldnames = [
        'rank_dev', 'config_id', 'label', 'use_fuzzy', 'min_len', 'max_len_diff', 'sim_threshold',
        'dev_all_intent_strict', 'dev_all_intent_acc', 'dev_all_action_acc', 'dev_all_target_acc',
        'dev_all_exact_match', 'dev_all_far', 'dev_all_fa_unknown', 'dev_all_wrong_actions', 'dev_all_unknown',
        'dev_sc_intent_strict', 'dev_sc_intent_acc', 'dev_sc_action_acc', 'dev_sc_target_acc',
        'dev_sc_exact_match', 'dev_sc_far', 'dev_sc_wrong_actions', 'dev_sc_unknown',
        'dev_sc_mean_us', 'dev_sc_median_us', 'dev_sc_p95_us',
    ]
    rank_lookup = {r['config']['config_id']: idx + 1 for idx, r in enumerate(ranked_dev)}
    with open(CSV_OUT_PATH, 'w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for r in dev_results:
            c = r['config']
            ma = r['all']
            ms = r['scoring_only']
            writer.writerow({
                'rank_dev': rank_lookup[c['config_id']],
                'config_id': c['config_id'],
                'label': c['label'],
                'use_fuzzy': c['use_fuzzy'],
                'min_len': '' if c['min_len'] is None else c['min_len'],
                'max_len_diff': '' if c['max_len_diff'] is None else c['max_len_diff'],
                'sim_threshold': '' if c['sim_threshold'] is None else f"{c['sim_threshold']:.2f}",
                'dev_all_intent_strict': ma['intent_acc_strict'],
                'dev_all_intent_acc': ma['intent_acc_acceptable'],
                'dev_all_action_acc': ma['action_acc'],
                'dev_all_target_acc': ma['target_acc'],
                'dev_all_exact_match': ma['exact_match_acc'],
                'dev_all_far': ma['false_action_rate'],
                'dev_all_fa_unknown': ma['false_action_on_unknown'],
                'dev_all_wrong_actions': ma['wrong_action_count'],
                'dev_all_unknown': ma['unknown_count'],
                'dev_sc_intent_strict': ms['intent_acc_strict'],
                'dev_sc_intent_acc': ms['intent_acc_acceptable'],
                'dev_sc_action_acc': ms['action_acc'],
                'dev_sc_target_acc': ms['target_acc'],
                'dev_sc_exact_match': ms['exact_match_acc'],
                'dev_sc_far': ms['false_action_rate'],
                'dev_sc_wrong_actions': ms['wrong_action_count'],
                'dev_sc_unknown': ms['unknown_count'],
                'dev_sc_mean_us': ms['mean_us'],
                'dev_sc_median_us': ms['median_us'],
                'dev_sc_p95_us': ms['p95_us'],
            })

    # 5. Đánh giá độc lập trên tập kiểm tra cuối cùng (test = 100 câu) — KHÔNG chỉnh tham số sau bước này!
    test_eval_configs = [baseline_dev['config'], selected_cfg, exact_dev['config']]
    seen_ids = set()
    unique_test_cfgs = []
    for c in test_eval_configs:
        if c['config_id'] not in seen_ids:
            seen_ids.add(c['config_id'])
            unique_test_cfgs.append(c)

    test_results = {c['config_id']: evaluate_config(c, test_items) for c in unique_test_cfgs}

    # 6. Kiểm tra nhanh trên 4 mẫu Faster-Whisper thực tế đã lưu trong evidence log
    real_whisper_eval = {}
    for c in unique_test_cfgs:
        eng = ConfigurableNluEngine(
            INTENTS_PATH,
            PLACES_SIM_PATH,
            min_len=c['min_len'] if c['use_fuzzy'] else 5,
            max_len_diff=c['max_len_diff'] if c['use_fuzzy'] else 2,
            sim_threshold=c['sim_threshold'] if c['use_fuzzy'] else 0.88,
            use_fuzzy=c['use_fuzzy'],
        )
        rows = []
        for s in REAL_WHISPER_LOGGED_SAMPLES:
            pr = eng.process(s['text'])
            rows.append({
                "source": s['source'],
                "text": s['text'],
                "expected_intent": s['expected_intent'],
                "expected_action": s['expected_action'],
                "predicted_intent": pr['intent'],
                "predicted_action": pr['action'],
                "score": round(float(pr['score']), 2),
                "match": pr['intent'] == s['expected_intent'] and pr['action'] == s['expected_action'],
            })
        real_whisper_eval[c['label']] = rows

    # 7. Vẽ biểu đồ ảnh hưởng tham số trên tập dev
    generate_plots(dev_results, selected_cfg)

    # 8. Lưu summary.json đầy đủ để phân tích và báo cáo
    def strip_preds(res):
        return {k: v for k, v in res.items() if k != 'predictions'}

    # Lưu riêng các ca sai của baseline, selected, exact trên dev & test + các ca khác biệt giữa 3 cấu hình
    def collect_errors(res):
        errs = []
        for p in res['predictions']:
            e = p['expected']
            pr = p['predicted']
            ok = (
                pr['intent'] in e['acceptable_intents']
                and pr['action'] == e['action']
                and pr['target'] == e['target']
                and pr['category'] == e['category']
            )
            if not ok:
                is_wrong_act = (pr['action'] is not None) and (
                    pr['action'] != e['action']
                    or pr['target'] != e['target']
                    or pr['category'] != e['category']
                )
                errs.append({**p, "is_wrong_action": is_wrong_act})
        return errs

    summary = {
        "dataset_metadata": dataset['metadata'],
        "selected_config": selected_cfg,
        "baseline_config": baseline_dev['config'],
        "exact_config": exact_dev['config'],
        "top10_dev": [
            {
                "rank": idx + 1,
                "config": r['config'],
                "all": r['all'],
                "scoring_only": r['scoring_only'],
            }
            for idx, r in enumerate(ranked_dev[:10])
        ],
        "bottom5_dev_by_safety": [
            {
                "config": r['config'],
                "all": r['all'],
                "scoring_only": r['scoring_only'],
            }
            for r in sorted(dev_results, key=lambda x: (-x['all']['wrong_action_count'], -x['all']['false_action_count']))[:5]
        ],
        "dev_comparison": {
            "baseline": strip_preds(baseline_dev),
            "selected": strip_preds(selected_dev),
            "exact_only": strip_preds(exact_dev),
        },
        "test_comparison": {
            "baseline": strip_preds(test_results[baseline_dev['config']['config_id']]),
            "selected": strip_preds(test_results[selected_cfg['config_id']]),
            "exact_only": strip_preds(test_results[exact_dev['config']['config_id']]),
        },
        "dev_errors": {
            "baseline": collect_errors(baseline_dev),
            "selected": collect_errors(selected_dev),
            "exact_only": collect_errors(exact_dev),
        },
        "test_errors": {
            "baseline": collect_errors(test_results[baseline_dev['config']['config_id']]),
            "selected": collect_errors(test_results[selected_cfg['config_id']]),
            "exact_only": collect_errors(test_results[exact_dev['config']['config_id']]),
        },
        "real_whisper_logged_eval": real_whisper_eval,
    }
    with open(SUMMARY_OUT_PATH, 'w', encoding='utf-8') as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    print("=== BENCHMARK COMPLETED (61 CONFIGS) ===")
    print(f"CSV  : {CSV_OUT_PATH}")
    print(f"JSON : {SUMMARY_OUT_PATH}")
    print(f"PLOT : {PLOT_OUT_PATH}")
    print("\n--- TOP 10 ON DEV (300 utterances, 280 scoring) ---")
    for row in summary['top10_dev']:
        c = row['config']
        ma = row['all']
        ms = row['scoring_only']
        print(
            f"#{row['rank']:2d} {c['label']:15s} | "
            f"ALL: exact={ma['exact_match_acc']:6.2f}% act={ma['action_acc']:6.2f}% tgt={ma['target_acc']:6.2f}% int={ma['intent_acc_acceptable']:6.2f}% wrong_act={ma['wrong_action_count']:2d} FAR={ma['false_action_rate']:5.2f}% unk={ma['unknown_count']:3d} | "
            f"SC: exact={ms['exact_match_acc']:6.2f}% mean={ms['mean_us']:6.1f}us p95={ms['p95_us']:6.1f}us"
        )

    print("\n--- DEV COMPARISON: BASELINE vs SELECTED vs EXACT_ONLY ---")
    for name in ('baseline', 'selected', 'exact_only'):
        r = summary['dev_comparison'][name]
        c = r['config']
        ma = r['all']
        ms = r['scoring_only']
        print(
            f"{name:10s} {c['label']:15s} | "
            f"ALL exact={ma['exact_match_acc']:6.2f}% act={ma['action_acc']:6.2f}% tgt={ma['target_acc']:6.2f}% int_acc={ma['intent_acc_acceptable']:6.2f}% int_str={ma['intent_acc_strict']:6.2f}% wrong_act={ma['wrong_action_count']:2d} FAR={ma['false_action_rate']:5.2f}% unk={ma['unknown_count']:3d} | "
            f"SC exact={ms['exact_match_acc']:6.2f}% mean={ms['mean_us']:6.1f}us med={ms['median_us']:6.1f}us p95={ms['p95_us']:6.1f}us"
        )

    print("\n--- HELD-OUT TEST (100 utterances, 92 scoring): BASELINE vs SELECTED vs EXACT_ONLY ---")
    for name in ('baseline', 'selected', 'exact_only'):
        r = summary['test_comparison'][name]
        c = r['config']
        ma = r['all']
        ms = r['scoring_only']
        print(
            f"{name:10s} {c['label']:15s} | "
            f"ALL exact={ma['exact_match_acc']:6.2f}% act={ma['action_acc']:6.2f}% tgt={ma['target_acc']:6.2f}% int_acc={ma['intent_acc_acceptable']:6.2f}% int_str={ma['intent_acc_strict']:6.2f}% wrong_act={ma['wrong_action_count']:2d} FAR={ma['false_action_rate']:5.2f}% unk={ma['unknown_count']:3d} | "
            f"SC exact={ms['exact_match_acc']:6.2f}% mean={ms['mean_us']:6.1f}us med={ms['median_us']:6.1f}us p95={ms['p95_us']:6.1f}us"
        )

    print("\n--- WORST 5 ON DEV BY WRONG ACTIONS ---")
    for row in summary['bottom5_dev_by_safety']:
        c = row['config']
        ma = row['all']
        print(f"  {c['label']:15s} | wrong_act={ma['wrong_action_count']:2d} FAR={ma['false_action_rate']:5.2f}% exact={ma['exact_match_acc']:6.2f}%")


if __name__ == '__main__':
    main()
