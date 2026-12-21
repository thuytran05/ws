#!/usr/bin/env python3
"""
run_scoring_survey.py — Khảo sát thực nghiệm Giai đoạn 2 trên NLU đã loại bỏ SequenceMatcher:
- Phương án A: S_new = S_base (không boost)
- Phương án B: S_new = max(S_base, B) + alpha * L (công thức hiện tại với B=90, alpha=5)
- Phương án C: S_new = S_base + alpha * L (cộng trực tiếp)
- Phương án D: S_new = S_base + alpha * max(0, L - 1) (chỉ cộng cho cụm ưu tiên đa từ L >= 2)
- Khảo sát ngưỡng chấp nhận: [25, 30, 35, 40, 45, 50, 55, 60, 70, 80]
- Khảo sát cơ chế priority: tắt priority (chỉ chọn theo điểm) vs bật priority với margin in [0, 5, 10, 15]
- Chọn cấu hình CHỈ trên tập dev (254 câu); đánh giá độc lập trên test (110 câu),
  tập bản đồ thật 22_10_c7 (80 câu trên places.json) và 4 mẫu Faster-Whisper thực tế đã lưu.
- Xuất đầy đủ bảng phân tích 23 ý định cho câu "Dẫn tôi đến cổng B1" trên places.json (22_10_c7).
"""

import csv
import json
import os
import re
import statistics
import sys
import time
from collections import Counter

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, '..', '..'))
sys.path.insert(0, PKG_DIR)

from airport_robot_voice.nlu import NluEngine, clean, content_words

INTENTS_PATH = os.path.join(PKG_DIR, 'config', 'intents.json')
PLACES_SIM_PATH = os.path.join(PKG_DIR, 'config', 'places_sim.json')
PLACES_REAL_PATH = os.path.join(PKG_DIR, 'config', 'places.json')
MAIN_DS_PATH = os.path.join(SCRIPT_DIR, 'dataset_voice_23intents.json')
REAL_DS_PATH = os.path.join(SCRIPT_DIR, 'dataset_real_22_10_c7.json')

MOTION_ACTIONS = {'navigate', 'replace', 'pause', 'resume', 'cancel'}
INFO_ACTIONS = {'help', 'status'}
THRESHOLDS = [25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 70.0, 80.0]

REAL_WHISPER_LOGGED_SAMPLES = [
    {"source": "faster_whisper_verification.log:L487", "text": "Mấy giờ rồi?", "expected_intent": "ask_time", "expected_action": None},
    {"source": "faster_whisper_verification.log:L488", "text": "Tình đồ ngay thơ mà ép, đúng không? Còn chưa nắm tay chưa?", "expected_intent": "unknown", "expected_action": None},
    {"source": "faster_whisper_verification.log:L489", "text": "Mình còn chung ngóc biết nhiều về nhau, đêm để ta lại ngắm sao.", "expected_intent": "unknown", "expected_action": None},
    {"source": "faster_whisper_verification.log:L490", "text": "Chẳng phải em muốn được anh cái tay Thầm thế vai câu xuất", "expected_intent": "unknown", "expected_action": None},
]


class ScoringExperimentEngine(NluEngine):
    """Lớp kế thừa NluEngine thay đổi riêng công thức cộng điểm, ngưỡng và priority."""

    def __init__(
        self,
        intents_file: str,
        places_file: str,
        formula: str = 'B',
        boost_floor: float = 90.0,
        alpha: float = 5.0,
        threshold: float = 35.0,
        use_priority: bool = True,
        priority_margin: float = 10.0,
    ):
        super().__init__(intents_file, places_file)
        self.formula = formula
        self.boost_floor = float(boost_floor)
        self.alpha = float(alpha)
        self.threshold = float(threshold)
        self.use_priority = bool(use_priority)
        self.priority_margin = float(priority_margin)

    def score_intent(self, words, norm_query, it):
        vocab = it['_vocab']
        boost = it['_boost_norm']
        base = self._score_one(words, vocab)
        if self.formula == 'A':
            return base
        matched_boost = [kw for kw in boost if kw and re.search(r'\b' + re.escape(kw) + r'\b', norm_query)]
        if not matched_boost:
            return base
        max_len = max(len(kw.split()) for kw in matched_boost)
        if self.formula == 'B':
            return max(base, self.boost_floor) + (max_len * self.alpha)
        elif self.formula == 'C':
            return base + (max_len * self.alpha)
        elif self.formula == 'D':
            return base + (max(0, max_len - 1) * self.alpha)
        raise ValueError(f"Unknown formula: {self.formula}")

    def match_intent(self, raw: str):
        norm = clean(raw)
        words = content_words(raw)
        scored = [(it, self.score_intent(words, norm, it)) for it in self.cfg['intents']]
        passed = [(it, s) for it, s in scored if s >= self.threshold]
        pool = passed if passed else scored
        pool_sorted = sorted(pool, key=lambda p: p[1], reverse=True)
        best, best_score = pool_sorted[0]
        if self.use_priority:
            close = [(it, s) for it, s in pool_sorted if best_score - s <= self.priority_margin]
            if len(close) > 1:
                best, best_score = max(close, key=lambda p: (int(p[0].get('priority', 1)), p[1]))
        return best, best_score


def percentile(sorted_vals, p):
    if not sorted_vals:
        return 0.0
    k = (len(sorted_vals) - 1) * (p / 100.0)
    f = int(k)
    c = min(f + 1, len(sorted_vals) - 1)
    return sorted_vals[f] if f == c else sorted_vals[f] + (sorted_vals[c] - sorted_vals[f]) * (k - f)


def compute_metrics(records, timings_us=None):
    n = len(records)
    if n == 0:
        return {}
    int_str = int_acc = act_ok = 0
    dest_n = dest_ok = 0
    exact_ok = exact_str = 0
    no_act_n = fa_all = fa_motion = fa_info = 0
    oos_n = fa_oos = fa_oos_motion = fa_oos_info = oos_rejected = 0
    valid_n = valid_ok = 0
    wrong_act_all = wrong_motion_act = wrong_info_act = wrong_act_or_target = 0
    unk_cnt = 0

    for it, pr in records:
        pi, pa, pt, pc = pr['intent'], pr['action'], pr['target'], pr['category']
        ei, ea, et, ec = it['expected_intent'], it['expected_action'], it['expected_target'], it['expected_category']
        e_accs = it['acceptable_intents']

        ok_is = (pi == ei)
        ok_ia = (pi in e_accs)
        ok_a = (pa == ea)
        ok_tc = (pt == et and pc == ec)

        int_str += int(ok_is)
        int_acc += int(ok_ia)
        act_ok += int(ok_a)

        if et is not None or ec is not None:
            dest_n += 1
            dest_ok += int(ok_tc)

        if ok_ia and ok_a and ok_tc:
            exact_ok += 1
        if ok_is and ok_a and ok_tc:
            exact_str += 1

        if ei == 'unknown':
            oos_n += 1
            if pi == 'unknown':
                oos_rejected += 1
            if pa is not None:
                fa_oos += 1
                if pa in MOTION_ACTIONS:
                    fa_oos_motion += 1
                elif pa in INFO_ACTIONS:
                    fa_oos_info += 1
        else:
            valid_n += 1
            if ok_ia and ok_a and ok_tc:
                valid_ok += 1

        if ea is None:
            no_act_n += 1
            if pa is not None:
                fa_all += 1
                if pa in MOTION_ACTIONS:
                    fa_motion += 1
                elif pa in INFO_ACTIONS:
                    fa_info += 1

        if pa is not None and (not ok_a or not ok_tc):
            wrong_act_all += 1
            if pa in MOTION_ACTIONS:
                wrong_motion_act += 1
            elif pa in INFO_ACTIONS:
                wrong_info_act += 1

        if (not ok_a) or (not ok_tc):
            wrong_act_or_target += 1

        if pi == 'unknown':
            unk_cnt += 1

    res = {
        "n": n,
        "dest_n": dest_n,
        "no_action_n": no_act_n,
        "oos_n": oos_n,
        "valid_n": valid_n,
        "intent_acc_strict": round(100.0 * int_str / n, 2),
        "intent_acc_acceptable": round(100.0 * int_acc / n, 2),
        "action_acc": round(100.0 * act_ok / n, 2),
        "target_acc": round(100.0 * dest_ok / dest_n, 2) if dest_n else 0.0,
        "exact_match_acc": round(100.0 * exact_ok / n, 2),
        "exact_match_strict_acc": round(100.0 * exact_str / n, 2),
        "valid_exact_acc": round(100.0 * valid_ok / valid_n, 2) if valid_n else 0.0,
        "oos_rejection_rate": round(100.0 * oos_rejected / oos_n, 2) if oos_n else 0.0,
        "far_non_actionable": round(100.0 * fa_all / no_act_n, 2) if no_act_n else 0.0,
        "fa_non_actionable_count": fa_all,
        "fa_motion_count": fa_motion,
        "fa_info_count": fa_info,
        "far_oos": round(100.0 * fa_oos / oos_n, 2) if oos_n else 0.0,
        "fa_oos_count": fa_oos,
        "fa_oos_motion_count": fa_oos_motion,
        "fa_oos_info_count": fa_oos_info,
        "wrong_action_count": wrong_act_all,
        "wrong_motion_action_count": wrong_motion_act,
        "wrong_info_action_count": wrong_info_act,
        "wrong_action_or_target_rate": round(100.0 * wrong_act_or_target / n, 2),
        "unknown_count": unk_cnt,
        "unknown_rate": round(100.0 * unk_cnt / n, 2),
    }
    if timings_us is not None:
        st = sorted(timings_us)
        res["mean_us"] = round(statistics.mean(st), 2)
        res["median_us"] = round(statistics.median(st), 2)
        res["p95_us"] = round(percentile(st, 95), 2)
    return res


def eval_cfg(cfg, items, places_path=PLACES_SIM_PATH, measure_time=False, repeats=3):
    eng = ScoringExperimentEngine(
        INTENTS_PATH, places_path,
        formula=cfg['formula'], boost_floor=cfg['B'], alpha=cfg['alpha'],
        threshold=cfg['threshold'], use_priority=cfg['use_priority'],
        priority_margin=cfg['priority_margin'],
    )
    preds = [eng.process(it['text']) for it in items]
    lats = None
    if measure_time:
        lats = []
        for it in items:
            txt = it['text']
            t0 = time.perf_counter_ns()
            for _ in range(repeats):
                eng.process(txt)
            t1 = time.perf_counter_ns()
            lats.append((t1 - t0) / 1000.0 / repeats)

    recs = list(zip(items, preds))
    sc_recs = [(it, pr) for it, pr in recs if it['processing_path'] == 'scoring']
    sc_lats = [lat for it, lat in zip(items, lats) if it['processing_path'] == 'scoring'] if lats else None
    return {
        "config": cfg,
        "all": compute_metrics(recs, lats),
        "scoring_only": compute_metrics(sc_recs, sc_lats),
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
            for it, pr in recs
        ],
    }


def breakdown_b1_real(cfg):
    eng = ScoringExperimentEngine(
        INTENTS_PATH, PLACES_REAL_PATH,
        formula=cfg['formula'], boost_floor=cfg['B'], alpha=cfg['alpha'],
        threshold=cfg['threshold'], use_priority=cfg['use_priority'],
        priority_margin=cfg['priority_margin'],
    )
    raw = "Dẫn tôi đến cổng B1"
    norm = clean(raw)
    words = content_words(raw)
    word_info = {}
    for w in words:
        intents_with_w = [it['name'] for it in eng.cfg['intents'] if w in it['_vocab']]
        word_info[w] = {
            "df": len(intents_with_w),
            "idf": round(eng.idf.get(w, 1.0), 6),
            "intents": intents_with_w,
        }
    rows = []
    for it in eng.cfg['intents']:
        base = eng._score_one(words, it['_vocab'])
        score = eng.score_intent(words, norm, it)
        matched_w = [w for w in words if w in it['_vocab']]
        matched_b = [kw for kw in it['_boost_norm'] if kw and re.search(r'\b' + re.escape(kw) + r'\b', norm)]
        rows.append({
            "intent": it['name'],
            "priority": int(it.get('priority', 1)),
            "action": it.get('action'),
            "matched_words": matched_w,
            "base_score": round(base, 4),
            "matched_boost": matched_b,
            "final_score": round(score, 4),
        })
    return {
        "raw": raw,
        "catalog": "places.json (22_10_c7)",
        "norm": norm,
        "content_words": words,
        "word_info": word_info,
        "total_weight": round(sum(eng.idf.get(w, 1.0) for w in words), 6),
        "intents": rows,
        "result": eng.process(raw),
    }


def rank_key(res):
    ma = res['all']
    ms = res['scoring_only']
    c = res['config']
    # Simplicity penalty: A (0) < C/D (1) < B (2); no priority (0) < priority (1)
    simplicity = (0 if c['formula'] == 'A' else (1 if c['formula'] in ('C', 'D') else 2)) + (1 if c['use_priority'] else 0)
    return (
        ma['wrong_motion_action_count'],       # 1. Tối thiểu hành động chuyển động/nhiệm vụ sai
        ma['fa_oos_count'],                    # 2. Tối thiểu false action trên câu ngoài phạm vi
        ma['wrong_action_count'],              #    và tổng hành động sai
        -ma['action_acc'],                     # 3. Cao nhất Action Acc
        -ma['target_acc'],                     #    và Target Acc
        -ma['valid_exact_acc'],                # 4. Bảo đảm yêu cầu hợp lệ đúng cao
        -ma['exact_match_acc'],                #    và Exact Match tổng thể
        -ms['exact_match_acc'],
        simplicity,                            # 5. Đơn giản, dễ giải thích
        ma.get('mean_us', 0.0),                # 6. Thời gian xử lý thấp
    )


def generate_plot(stage1_results, stage2_results, selected_cfg):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(14, 9.8), dpi=150)

    # Panel A & B: Compare representative formulas A, B(90,5), C(5), C(10), D(10) across thresholds on dev
    reps = [
        ("A: S_base", 'A', 0.0, 0.0, '#1f77b4', 'o'),
        ("B: max(S,90)+5L (cũ)", 'B', 90.0, 5.0, '#d62728', 's'),
        ("C: S_base+5L", 'C', 0.0, 5.0, '#ff7f0e', '^'),
        ("C: S_base+10L", 'C', 0.0, 10.0, '#9467bd', 'v'),
        ("D: S_base+10(L-1)", 'D', 0.0, 10.0, '#2ca02c', 'D'),
    ]

    axA, axB = axes[0, 0], axes[0, 1]
    for lbl, f, B, a, col, mk in reps:
        sub = [
            r for r in stage1_results
            if r['config']['formula'] == f and abs(r['config']['B'] - B) < 1e-6 and abs(r['config']['alpha'] - a) < 1e-6
        ]
        sub.sort(key=lambda r: r['config']['threshold'])
        ths = [r['config']['threshold'] for r in sub]
        axA.plot(ths, [r['all']['exact_match_acc'] for r in sub], marker=mk, color=col, linewidth=2, label=lbl)
        axB.plot(ths, [r['all']['wrong_motion_action_count'] for r in sub], marker=mk, color=col, linewidth=2, label=lbl)

    axA.set_title('A. Exact Match Accuracy trên tập dev (254 câu) theo ngưỡng')
    axA.set_xlabel('Ngưỡng chấp nhận (threshold)')
    axA.set_ylabel('Exact Match Accuracy (%)')
    axA.set_xticks(THRESHOLDS)
    axA.grid(True, alpha=0.3)
    axA.legend(fontsize=8.5)

    axB.set_title('B. Số câu phát sinh hành động chuyển động/nhiệm vụ sai (dev)')
    axB.set_xlabel('Ngưỡng chấp nhận (threshold)')
    axB.set_ylabel('Wrong Motion/Mission Actions (số câu)')
    axB.set_xticks(THRESHOLDS)
    axB.grid(True, alpha=0.3)
    axB.legend(fontsize=8.5)

    # Panel C: Trade-off Valid Exact Match vs OOS Rejection Rate across thresholds for B(90,5), C(5), D(10), A
    axC = axes[1, 0]
    for lbl, f, B, a, col, mk in reps:
        sub = [
            r for r in stage1_results
            if r['config']['formula'] == f and abs(r['config']['B'] - B) < 1e-6 and abs(r['config']['alpha'] - a) < 1e-6
        ]
        sub.sort(key=lambda r: r['config']['threshold'])
        xs = [r['all']['oos_rejection_rate'] for r in sub]
        ys = [r['all']['valid_exact_acc'] for r in sub]
        axC.plot(xs, ys, marker=mk, color=col, linewidth=2, label=lbl)
        for r in sub:
            if r['config']['threshold'] in (35.0, 50.0, 60.0):
                axC.annotate(f"{int(r['config']['threshold'])}", (r['all']['oos_rejection_rate'], r['all']['valid_exact_acc']), fontsize=7, xytext=(3, 2), textcoords='offset points', color=col)
    axC.set_title('C. Đánh đổi Từ chối ngoài phạm vi (OOS) vs Đúng yêu cầu hợp lệ (dev)')
    axC.set_xlabel('Tỷ lệ từ chối đúng câu OOS (%)')
    axC.set_ylabel('Tỷ lệ đúng Exact Match câu hợp lệ (%)')
    axC.grid(True, alpha=0.3)
    axC.legend(fontsize=8.5)

    # Panel D: Priority ablation on selected formula & baseline
    axD = axes[1, 1]
    sel_f, sel_B, sel_a, sel_th = selected_cfg['formula'], selected_cfg['B'], selected_cfg['alpha'], selected_cfg['threshold']
    p_sub = [
        r for r in stage2_results
        if r['config']['formula'] == sel_f and abs(r['config']['B'] - sel_B) < 1e-6
        and abs(r['config']['alpha'] - sel_a) < 1e-6 and abs(r['config']['threshold'] - sel_th) < 1e-6
    ]
    p_sub.sort(key=lambda r: (-1 if not r['config']['use_priority'] else r['config']['priority_margin']))
    plabels = ['No prio' if not r['config']['use_priority'] else f"pm={int(r['config']['priority_margin'])}" for r in p_sub]
    x = list(range(len(plabels)))
    axD.bar([i - 0.18 for i in x], [r['all']['exact_match_acc'] for r in p_sub], width=0.34, color='#1f77b4', label='Exact Match (%)')
    axD.bar([i + 0.18 for i in x], [r['all']['action_acc'] for r in p_sub], width=0.34, color='#2ca02c', label='Action Acc (%)')
    axD.set_title(f"D. Ảnh hưởng cơ chế priority trên {sel_f}(B={int(sel_B)},a={int(sel_a)},th={int(sel_th)})")
    axD.set_xlabel('Cơ chế ưu tiên (priority)')
    axD.set_ylabel('Tỷ lệ (%)')
    axD.set_xticks(x)
    axD.set_xticklabels(plabels)
    axD.set_ylim(75, 100)
    axD.grid(True, axis='y', alpha=0.3)
    axD.legend(fontsize=8.5)

    fig.suptitle(
        f"Khảo sát công thức cộng điểm, ngưỡng và priority NLU (không SequenceMatcher; chọn trên dev: {selected_cfg['label']})",
        fontsize=12, fontweight='bold',
    )
    plt.tight_layout(rect=[0, 0, 1, 0.96])
    plt.savefig(os.path.join(SCRIPT_DIR, 'plot_scoring_survey.png'), dpi=150)
    plt.close(fig)


def main():
    main_ds = json.load(open(MAIN_DS_PATH, encoding='utf-8'))
    real_ds = json.load(open(REAL_DS_PATH, encoding='utf-8'))
    dev_items = [it for it in main_ds['items'] if it['split'] == 'dev']
    test_items = [it for it in main_ds['items'] if it['split'] == 'test']
    real_items = real_ds['items']

    # 1. Verify exact bit-for-bit parity between production NluEngine (post Phase 1) and Baseline ScoringExperimentEngine
    prod_sim = NluEngine(INTENTS_PATH, PLACES_SIM_PATH)
    base_cfg = {"label": "BASE_B(90,5)_th35_pm10", "formula": "B", "B": 90.0, "alpha": 5.0, "threshold": 35.0, "use_priority": True, "priority_margin": 10.0}
    sub_sim = ScoringExperimentEngine(INTENTS_PATH, PLACES_SIM_PATH, 'B', 90.0, 5.0, 35.0, True, 10.0)
    for it in main_ds['items']:
        p1, p2 = prod_sim.process(it['text']), sub_sim.process(it['text'])
        for k in ('intent', 'action', 'target', 'category', 'score'):
            assert p1[k] == p2[k], f"Parity mismatch on {it['id']} {k}: {p1[k]} vs {p2[k]}"

        is_neg, _ = prod_sim.check_negation(it['text'])
        tgts = prod_sim.extract_all_targets(it['text'])
        act_path = 'rule_based' if (is_neg or len(tgts) > 1) else 'scoring'
        assert act_path == it['processing_path'], f"Path mismatch on {it['id']} {it['text']!r}: {act_path} != {it['processing_path']}"

    prod_real = NluEngine(INTENTS_PATH, PLACES_REAL_PATH)
    for it in real_items:
        is_neg, _ = prod_real.check_negation(it['text'])
        tgts = prod_real.extract_all_targets(it['text'])
        act_path = 'rule_based' if (is_neg or len(tgts) > 1) else 'scoring'
        assert act_path == it['processing_path'], f"Real path mismatch on {it['id']} {it['text']!r}: {act_path} != {it['processing_path']}"

    # 2. Stage 1: Formula x Threshold survey on dev (16 formulas x 10 thresholds = 160 configs)
    formula_specs = [
        ('A', 0.0, 0.0),
        ('B', 70.0, 5.0),
        ('B', 80.0, 5.0),
        ('B', 90.0, 0.0),
        ('B', 90.0, 3.0),
        ('B', 90.0, 5.0),
        ('B', 90.0, 10.0),
        ('C', 0.0, 3.0),
        ('C', 0.0, 5.0),
        ('C', 0.0, 10.0),
        ('C', 0.0, 15.0),
        ('C', 0.0, 20.0),
        ('D', 0.0, 5.0),
        ('D', 0.0, 10.0),
        ('D', 0.0, 15.0),
        ('D', 0.0, 20.0),
    ]
    stage1_results = []
    for f, B, a in formula_specs:
        for th in THRESHOLDS:
            lbl = f"{f}({int(B)},{int(a)})_th{int(th)}_pm10"
            cfg = {"label": lbl, "formula": f, "B": B, "alpha": a, "threshold": th, "use_priority": True, "priority_margin": 10.0}
            stage1_results.append(eval_cfg(cfg, dev_items, measure_time=False))

    # Write Stage 1 CSV
    s1_csv = os.path.join(SCRIPT_DIR, 'stage1_formula_threshold.csv')
    s1_fields = [
        'label', 'formula', 'B', 'alpha', 'threshold',
        'dev_exact', 'dev_valid_exact', 'dev_action_acc', 'dev_target_acc',
        'dev_intent_acc', 'dev_oos_rej', 'dev_far_non_act', 'dev_far_oos',
        'dev_wrong_motion_act', 'dev_wrong_info_act', 'dev_wrong_act_all',
        'dev_unknown_rate', 'dev_sc_exact', 'dev_sc_wrong_motion_act',
    ]
    with open(s1_csv, 'w', encoding='utf-8', newline='') as f_out:
        w = csv.DictWriter(f_out, fieldnames=s1_fields)
        w.writeheader()
        for r in stage1_results:
            c, ma, ms = r['config'], r['all'], r['scoring_only']
            w.writerow({
                'label': c['label'], 'formula': c['formula'], 'B': c['B'], 'alpha': c['alpha'], 'threshold': c['threshold'],
                'dev_exact': ma['exact_match_acc'], 'dev_valid_exact': ma['valid_exact_acc'],
                'dev_action_acc': ma['action_acc'], 'dev_target_acc': ma['target_acc'],
                'dev_intent_acc': ma['intent_acc_acceptable'], 'dev_oos_rej': ma['oos_rejection_rate'],
                'dev_far_non_act': ma['far_non_actionable'], 'dev_far_oos': ma['far_oos'],
                'dev_wrong_motion_act': ma['wrong_motion_action_count'], 'dev_wrong_info_act': ma['wrong_info_action_count'],
                'dev_wrong_act_all': ma['wrong_action_count'], 'dev_unknown_rate': ma['unknown_rate'],
                'dev_sc_exact': ms['exact_match_acc'], 'dev_sc_wrong_motion_act': ms['wrong_motion_action_count'],
            })

    # Pick best (formula, B, alpha, th) per formula family A, B, C, D + baseline for Stage 2 priority ablation
    best_by_family = {}
    for fam in ('A', 'B', 'C', 'D'):
        fam_res = [r for r in stage1_results if r['config']['formula'] == fam]
        fam_res.sort(key=rank_key)
        best_by_family[fam] = fam_res[0]['config']

    # Also include baseline B(90,5)_th35 and top-3 overall from Stage 1
    s1_ranked = sorted(stage1_results, key=rank_key)
    s2_seeds = [base_cfg] + [best_by_family[f] for f in ('A', 'B', 'C', 'D')] + [r['config'] for r in s1_ranked[:3]]
    seen_s2 = set()
    unique_s2_seeds = []
    for c in s2_seeds:
        key = (c['formula'], c['B'], c['alpha'], c['threshold'])
        if key not in seen_s2:
            seen_s2.add(key)
            unique_s2_seeds.append(c)

    stage2_results = []
    for seed_c in unique_s2_seeds:
        for use_p, pm in [(False, 0.0), (True, 0.0), (True, 5.0), (True, 10.0), (True, 15.0)]:
            plbl = 'noprio' if not use_p else f'pm{int(pm)}'
            lbl = f"{seed_c['formula']}({int(seed_c['B'])},{int(seed_c['alpha'])})_th{int(seed_c['threshold'])}_{plbl}"
            cfg = {
                "label": lbl, "formula": seed_c['formula'], "B": seed_c['B'],
                "alpha": seed_c['alpha'], "threshold": seed_c['threshold'],
                "use_priority": use_p, "priority_margin": pm,
            }
            stage2_results.append(eval_cfg(cfg, dev_items, measure_time=True, repeats=3))

    s2_ranked = sorted(stage2_results, key=rank_key)
    selected_dev = s2_ranked[0]
    selected_cfg = selected_dev['config']
    baseline_dev = next(
        r for r in stage2_results
        if r['config']['formula'] == 'B' and r['config']['B'] == 90.0 and r['config']['alpha'] == 5.0
        and r['config']['threshold'] == 35.0 and r['config']['use_priority'] and r['config']['priority_margin'] == 10.0
    )

    # Write Stage 2 CSV
    s2_csv = os.path.join(SCRIPT_DIR, 'stage2_priority_ablation.csv')
    s2_fields = [
        'rank', 'label', 'formula', 'B', 'alpha', 'threshold', 'use_priority', 'priority_margin',
        'dev_exact', 'dev_valid_exact', 'dev_action_acc', 'dev_target_acc',
        'dev_intent_acc', 'dev_oos_rej', 'dev_far_non_act', 'dev_far_oos',
        'dev_wrong_motion_act', 'dev_wrong_info_act', 'dev_wrong_act_all',
        'dev_unknown_rate', 'dev_sc_exact', 'mean_us', 'median_us', 'p95_us',
    ]
    with open(s2_csv, 'w', encoding='utf-8', newline='') as f_out:
        w = csv.DictWriter(f_out, fieldnames=s2_fields)
        w.writeheader()
        for idx, r in enumerate(s2_ranked, 1):
            c, ma, ms = r['config'], r['all'], r['scoring_only']
            w.writerow({
                'rank': idx, 'label': c['label'], 'formula': c['formula'], 'B': c['B'], 'alpha': c['alpha'],
                'threshold': c['threshold'], 'use_priority': c['use_priority'], 'priority_margin': c['priority_margin'],
                'dev_exact': ma['exact_match_acc'], 'dev_valid_exact': ma['valid_exact_acc'],
                'dev_action_acc': ma['action_acc'], 'dev_target_acc': ma['target_acc'],
                'dev_intent_acc': ma['intent_acc_acceptable'], 'dev_oos_rej': ma['oos_rejection_rate'],
                'dev_far_non_act': ma['far_non_actionable'], 'dev_far_oos': ma['far_oos'],
                'dev_wrong_motion_act': ma['wrong_motion_action_count'], 'dev_wrong_info_act': ma['wrong_info_action_count'],
                'dev_wrong_act_all': ma['wrong_action_count'], 'dev_unknown_rate': ma['unknown_rate'],
                'dev_sc_exact': ms['exact_match_acc'], 'mean_us': ms['mean_us'], 'median_us': ms['median_us'], 'p95_us': ms['p95_us'],
            })

    # 3. Stage 3: Independent evaluation on held-out test (110) + real 22_10_c7 (80) + 4 real Whisper samples
    # Compare: Baseline (B(90,5)_th35_pm10), Best-A, Best-B, Best-C, Best-D, and Selected!
    eval_cfgs = [baseline_dev['config'], selected_cfg]
    for fam in ('A', 'B', 'C', 'D'):
        best_fam_s2 = next(r['config'] for r in s2_ranked if r['config']['formula'] == fam)
        if all(best_fam_s2['label'] != x['label'] for x in eval_cfgs):
            eval_cfgs.append(best_fam_s2)

    test_eval = {c['label']: eval_cfg(c, test_items, PLACES_SIM_PATH, measure_time=True, repeats=3) for c in eval_cfgs}
    real_eval = {c['label']: eval_cfg(c, real_items, PLACES_REAL_PATH, measure_time=True, repeats=3) for c in eval_cfgs}

    whisper_eval = {}
    for c in [baseline_dev['config'], selected_cfg]:
        eng = ScoringExperimentEngine(INTENTS_PATH, PLACES_REAL_PATH, c['formula'], c['B'], c['alpha'], c['threshold'], c['use_priority'], c['priority_margin'])
        whisper_eval[c['label']] = [
            {**s, "pred_intent": eng.process(s['text'])['intent'], "pred_action": eng.process(s['text'])['action'], "score": round(eng.process(s['text'])['score'], 2)}
            for s in REAL_WHISPER_LOGGED_SAMPLES
        ]

    # Diagnose low-S_base boosted utterances on dev for baseline vs selected
    base_eng = ScoringExperimentEngine(INTENTS_PATH, PLACES_SIM_PATH, 'B', 90.0, 5.0, 35.0, True, 10.0)
    low_base_boosted = []
    for it in dev_items:
        if it['processing_path'] != 'scoring':
            continue
        norm = clean(it['text'])
        words = content_words(it['text'])
        best_it, best_sc = base_eng.match_intent(it['text'])
        s_base = base_eng._score_one(words, best_it['_vocab'])
        if s_base < 60.0 and best_sc >= 90.0:
            low_base_boosted.append({
                "id": it['id'], "bucket": it['bucket'], "text": it['text'],
                "expected": f"{it['expected_intent']}/{it['expected_action']}",
                "baseline_pred": f"{best_it['name']}/{best_it.get('action')}",
                "s_base": round(s_base, 2), "s_boosted": round(best_sc, 2),
            })

    # Per-ID error diff between baseline and selected on dev, test, and real_22_10_c7
    def err_diff(res_b, res_s):
        def errs(res):
            out = {}
            for p in res['predictions']:
                e, pr = p['expected'], p['predicted']
                ok = (pr['intent'] in e['acceptable_intents'] and pr['action'] == e['action'] and pr['target'] == e['target'] and pr['category'] == e['category'])
                if not ok:
                    out[p['id']] = p
            return out
        eb, es = errs(res_b), errs(res_s)
        return {
            "fixed_ids": sorted(set(eb) - set(es)),
            "regressed_ids": sorted(set(es) - set(eb)),
            "fixed_details": [eb[k] for k in sorted(set(eb) - set(es))],
            "regressed_details": [es[k] for k in sorted(set(es) - set(eb))],
            "remaining_selected_errors": [es[k] for k in sorted(es)],
        }

    # Generate plots
    generate_plot(stage1_results, stage2_results, selected_cfg)

    def strip(r):
        return {k: v for k, v in r.items() if k != 'predictions'}

    summary = {
        "baseline_config": baseline_dev['config'],
        "selected_config": selected_cfg,
        "best_by_family_stage1": best_by_family,
        "top10_stage2_dev": [strip(r) for r in s2_ranked[:10]],
        "dev_comparison": {c['label']: strip(next(r for r in stage2_results if r['config']['label'] == c['label'])) for c in eval_cfgs},
        "test_comparison": {k: strip(v) for k, v in test_eval.items()},
        "real_22_10_c7_comparison": {k: strip(v) for k, v in real_eval.items()},
        "error_diffs": {
            "dev": err_diff(baseline_dev, selected_dev),
            "test": err_diff(test_eval[baseline_dev['config']['label']], test_eval[selected_cfg['label']]),
            "real_22_10_c7": err_diff(real_eval[baseline_dev['config']['label']], real_eval[selected_cfg['label']]),
        },
        "low_base_boosted_on_dev": low_base_boosted,
        "real_whisper_logged_eval": whisper_eval,
        "b1_real_breakdown_baseline": breakdown_b1_real(baseline_dev['config']),
        "b1_real_breakdown_selected": breakdown_b1_real(selected_cfg),
    }
    with open(os.path.join(SCRIPT_DIR, 'summary.json'), 'w', encoding='utf-8') as f_out:
        json.dump(summary, f_out, ensure_ascii=False, indent=2)

    print("=== PHASE 2 SCORING SURVEY COMPLETED ===")
    print("\n--- TOP 10 STAGE 2 ON DEV (254 total, 227 scoring) ---")
    for idx, r in enumerate(s2_ranked[:10], 1):
        c, ma, ms = r['config'], r['all'], r['scoring_only']
        print(
            f"#{idx:2d} {c['label']:24s} | wm_act={ma['wrong_motion_action_count']:2d} fa_oos={ma['fa_oos_count']:2d} ({ma['far_oos']:5.2f}%) "
            f"oos_rej={ma['oos_rejection_rate']:5.1f}% valid={ma['valid_exact_acc']:5.1f}% exact={ma['exact_match_acc']:5.2f}% "
            f"act={ma['action_acc']:5.2f}% tgt={ma['target_acc']:5.2f}% mean={ms['mean_us']:5.1f}us"
        )

    print("\n--- DEV vs HELD-OUT TEST vs REAL 22_10_c7 ---")
    for sp_name, cmap in (("DEV(254)", summary['dev_comparison']), ("TEST(110)", summary['test_comparison']), ("REAL_22_10_c7(80)", summary['real_22_10_c7_comparison'])):
        print(f"\n[{sp_name}]")
        for lbl, r in cmap.items():
            ma, ms = r['all'], r['scoring_only']
            print(
                f"  {lbl:24s} | exact={ma['exact_match_acc']:5.2f}% valid={ma['valid_exact_acc']:5.1f}% act={ma['action_acc']:5.2f}% tgt={ma['target_acc']:5.2f}% "
                f"oos_rej={ma['oos_rejection_rate']:5.1f}% far_oos={ma['far_oos']:5.2f}% wm_act={ma['wrong_motion_action_count']:2d} wi_act={ma['wrong_info_action_count']:2d} unk={ma['unknown_count']:3d} mean={ms['mean_us']:5.1f}us"
            )

    print("\n--- ERROR DIFFS (BASELINE -> SELECTED) ---")
    for sp in ('dev', 'test', 'real_22_10_c7'):
        d = summary['error_diffs'][sp]
        print(f"  {sp:14s}: fixed={len(d['fixed_ids'])} {d['fixed_ids'][:10]} | regressed={len(d['regressed_ids'])} {d['regressed_ids']}")
        for reg in d['regressed_details']:
            print(f"    REG {reg['id']} [{reg['bucket']}] {reg['text']!r} -> {reg['predicted']['intent']}/{reg['predicted']['action']} (score={reg['predicted']['score']}) exp={reg['expected']['intent']}/{reg['expected']['action']}")


if __name__ == '__main__':
    main()
