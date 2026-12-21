#!/usr/bin/env python3
"""
eval_production_nlu_and_v2.py
- Tạo tập đánh giá độc lập mới dataset_independent_v2.json (120 câu theo họ câu trên places.json 22_10_c7),
  kiểm chứng 0 câu trùng sau chuẩn hóa với dataset_voice_23intents.json và dataset_real_22_10_c7.json.
- Đánh giá trực tiếp mã nguồn sản phẩm NluEngine (C(20, 80), không priority, có các bản sửa nguyên nhân gốc),
  không dùng subclass mô phỏng công thức.
- Xuất bảng phân tích 10 câu yêu cầu ở Mục 2 và bảng đủ 23 ý định cho câu "Dẫn tôi đến cổng B1" trên places.json.
"""

import json
import os
import re
import statistics
import sys
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, '..', '..'))
sys.path.insert(0, PKG_DIR)
sys.path.insert(0, SCRIPT_DIR)

from airport_robot_voice.nlu import (
    NluEngine,
    STOPWORDS,
    clean,
    delexicalize_gate_codes,
    intent_content_words,
    tokenize,
)
import run_scoring_survey as rss

INTENTS_PATH = os.path.join(PKG_DIR, 'config', 'intents.json')
PLACES_SIM_PATH = os.path.join(PKG_DIR, 'config', 'places_sim.json')
PLACES_REAL_PATH = os.path.join(PKG_DIR, 'config', 'places.json')
V2_PATH = os.path.join(SCRIPT_DIR, 'dataset_independent_v2.json')
OUT_PATH = os.path.join(SCRIPT_DIR, 'production_eval_summary.json')


def _item(iid, family, text, ei, ea, et=None, ec=None, acc=None, path='scoring'):
    return {
        'id': iid,
        'bucket': family,
        'processing_path': path,
        'text': text,
        'expected_intent': ei,
        'acceptable_intents': acc if acc is not None else [ei],
        'expected_action': ea,
        'expected_target': et,
        'expected_category': ec,
    }


def build_independent_v2():
    """120 câu đánh giá độc lập mới theo 7 họ câu trên bản đồ thật 22_10_c7 (places.json)."""
    gate_acc = ['guide_me', 'ask_gate_location']
    checkin_acc = ['guide_me', 'ask_checkin']
    info_acc = ['guide_me', 'ask_info_desk']
    toilet_acc = ['guide_me', 'ask_toilet']

    rows = [
        # --- Family 1: gate_navigation (20) ---
        _item('N001', 'gate_navigation', 'Mình cần đi ra cổng B1 ngay bây giờ', 'guide_me', 'navigate', 'gate_b1', 'gate', gate_acc),
        _item('N002', 'gate_navigation', 'Chỉ đường cho tôi ra cổng B1', 'guide_me', 'navigate', 'gate_b1', 'gate', gate_acc),
        _item('N003', 'gate_navigation', 'Cửa B1 nằm ở lối nào thế', 'ask_gate_location', 'navigate', 'gate_b1', 'gate', gate_acc),
        _item('N004', 'gate_navigation', 'Đưa mình tới cổng b một nhé', 'guide_me', 'navigate', 'gate_b1', 'gate', gate_acc),
        _item('N005', 'gate_navigation', 'Cổng bê một đi hướng nào vậy', 'ask_gate_location', 'navigate', 'gate_b1', 'gate', gate_acc),
        _item('N006', 'gate_navigation', 'Gate B1 ở góc nào thế bạn', 'ask_gate_location', 'navigate', 'gate_b1', 'gate', gate_acc),
        _item('N007', 'gate_navigation', 'Dẫn mình sang cổng B2 với', 'guide_me', 'navigate', 'gate_b2', 'gate', gate_acc),
        _item('N008', 'gate_navigation', 'Tôi cần tới cổng B2 gấp', 'guide_me', 'navigate', 'gate_b2', 'gate', gate_acc),
        _item('N009', 'gate_navigation', 'Cổng bê hai ở phía nào vậy', 'ask_gate_location', 'navigate', 'gate_b2', 'gate', gate_acc),
        _item('N010', 'gate_navigation', 'Cho mình hỏi cửa B2 ở đâu', 'ask_gate_location', 'navigate', 'gate_b2', 'gate', gate_acc),
        _item('N011', 'gate_navigation', 'Đi cùng tôi ra cổng b hai nhé', 'guide_me', 'navigate', 'gate_b2', 'gate', gate_acc),
        _item('N012', 'gate_navigation', 'Gate B2 nằm chỗ nào', 'ask_gate_location', 'navigate', 'gate_b2', 'gate', gate_acc),
        _item('N013', 'gate_navigation', 'Dẫn tôi ra cổng B3 được không', 'guide_me', 'navigate', 'gate_b3', 'gate', gate_acc),
        _item('N014', 'gate_navigation', 'Đưa tôi tới cửa B3 đi bạn', 'guide_me', 'navigate', 'gate_b3', 'gate', gate_acc),
        _item('N015', 'gate_navigation', 'Cổng bê ba ở đâu thế ạ', 'ask_gate_location', 'navigate', 'gate_b3', 'gate', gate_acc),
        _item('N016', 'gate_navigation', 'Mình tìm cổng b ba mãi không thấy', 'ask_gate_location', 'navigate', 'gate_b3', 'gate', gate_acc),
        _item('N017', 'gate_navigation', 'Gate B3 đi lối nào bạn ơi', 'ask_gate_location', 'navigate', 'gate_b3', 'gate', gate_acc),
        _item('N018', 'gate_navigation', 'Làm ơn đưa tôi đến cổng B3', 'guide_me', 'navigate', 'gate_b3', 'gate', gate_acc),
        _item('N019', 'gate_navigation', 'Bạn dẫn mình tới cổng B1 nhé', 'guide_me', 'navigate', 'gate_b1', 'gate', gate_acc),
        _item('N020', 'gate_navigation', 'Chỉ giúp tôi đường đến cổng B2', 'guide_me', 'navigate', 'gate_b2', 'gate', gate_acc),

        # --- Family 2: facility_navigation on 22_10_c7 (18) ---
        _item('N021', 'facility_navigation', 'Dẫn mình đến quầy làm thủ tục nhé', 'guide_me', 'navigate', 'checkin', 'checkin', checkin_acc),
        _item('N022', 'facility_navigation', 'Quầy vé ở phía nào thế bạn', 'ask_checkin', 'navigate', 'checkin', 'checkin', checkin_acc),
        _item('N023', 'facility_navigation', 'Cho mình tới khu check in với', 'ask_checkin', 'navigate', 'checkin', 'checkin', checkin_acc),
        _item('N024', 'facility_navigation', 'Mình cần làm thủ tục lên máy bay', 'ask_checkin', 'navigate', 'checkin', 'checkin', checkin_acc),
        _item('N025', 'facility_navigation', 'Quầy thủ tục nằm chỗ nào ạ', 'ask_checkin', 'navigate', 'checkin', 'checkin', checkin_acc),
        _item('N026', 'facility_navigation', 'Đưa tôi qua quầy check in', 'guide_me', 'navigate', 'checkin', 'checkin', checkin_acc),
        _item('N027', 'facility_navigation', 'Bàn thông tin nằm ở đâu vậy', 'ask_info_desk', 'navigate', 'info_desk', 'info', info_acc),
        _item('N028', 'facility_navigation', 'Dẫn mình ra quầy hỗ trợ với', 'guide_me', 'navigate', 'info_desk', 'info', info_acc),
        _item('N029', 'facility_navigation', 'Quầy thông tin đi lối nào thế', 'ask_info_desk', 'navigate', 'info_desk', 'info', info_acc),
        _item('N030', 'facility_navigation', 'Cho tôi đến gặp nhân viên sân bay', 'ask_info_desk', 'navigate', 'info_desk', 'info', info_acc),
        _item('N031', 'facility_navigation', 'Đưa tôi đến quầy thông tin nhé', 'guide_me', 'navigate', 'info_desk', 'info', info_acc),
        _item('N032', 'facility_navigation', 'Chỉ đường tới bàn thông tin giúp tôi', 'guide_me', 'navigate', 'info_desk', 'info', info_acc),
        _item('N033', 'facility_navigation', 'Nhà vệ sinh đi lối nào bạn ơi', 'ask_toilet', 'navigate', 'toilet_1', 'toilet', toilet_acc),
        _item('N034', 'facility_navigation', 'Dẫn mình tới phòng vệ sinh với', 'guide_me', 'navigate', 'toilet_1', 'toilet', toilet_acc),
        _item('N035', 'facility_navigation', 'Cho mình qua nhà vệ sinh chút', 'ask_toilet', 'navigate', 'toilet_1', 'toilet', toilet_acc),
        _item('N036', 'facility_navigation', 'Toilet nằm ở khu nào thế', 'ask_toilet', 'navigate', 'toilet_1', 'toilet', toilet_acc),
        _item('N037', 'facility_navigation', 'Đưa tôi ra phòng vệ sinh gấp', 'guide_me', 'navigate', 'toilet_1', 'toilet', toilet_acc),
        _item('N038', 'facility_navigation', 'Tôi cần đi nhà vệ sinh ngay', 'ask_toilet', 'navigate', 'toilet_1', 'toilet', toilet_acc),

        # --- Family 3: nonexistent_and_missing (12) ---
        _item('N039', 'nonexistent_and_missing', 'Dẫn tôi đến cổng B4 nhé', 'place_not_found', None),
        _item('N040', 'nonexistent_and_missing', 'Cổng B7 ở đâu thế bạn', 'place_not_found', None),
        _item('N041', 'nonexistent_and_missing', 'Đưa tôi tới cổng C5', 'place_not_found', None),
        _item('N042', 'nonexistent_and_missing', 'Cổng D1 nằm ở đâu ạ', 'place_not_found', None),
        _item('N043', 'nonexistent_and_missing', 'Cho tôi tới cổng A6', 'place_not_found', None),
        _item('N044', 'nonexistent_and_missing', 'Cổng số 12 ở chỗ nào', 'place_not_found', None),
        _item('N045', 'nonexistent_and_missing', 'Dẫn tôi đến khu ăn uống', 'place_not_found', None),
        _item('N046', 'nonexistent_and_missing', 'Băng chuyền hành lý ở đâu ạ', 'place_not_found', None),
        _item('N047', 'nonexistent_and_missing', 'Cây ATM ở chỗ nào vậy', 'place_not_found', None),
        _item('N048', 'nonexistent_and_missing', 'Cửa kiểm tra an ninh ở đâu', 'place_not_found', None),
        _item('N049', 'nonexistent_and_missing', 'Làm ơn chỉ đường giúp tôi', 'missing_destination', None),
        _item('N050', 'nonexistent_and_missing', 'Bạn dẫn đường cho mình nhé', 'missing_destination', None),

        # --- Family 4: mission_control including status safety (22) ---
        _item('N051', 'mission_control', 'Khoan đã robot ơi', 'pause_robot', 'pause'),
        _item('N052', 'mission_control', 'Đứng lại chờ mình chút nhé', 'pause_robot', 'pause'),
        _item('N053', 'mission_control', 'Tạm dừng một lát đi bạn', 'pause_robot', 'pause'),
        _item('N054', 'mission_control', 'Chờ tôi buộc dây giày một chút', 'pause_robot', 'pause'),
        _item('N055', 'mission_control', 'Mình sẵn sàng rồi đi tiếp nhé', 'resume_robot', 'resume'),
        _item('N056', 'mission_control', 'Tiếp tục dẫn đường đi bạn', 'resume_robot', 'resume'),
        _item('N057', 'mission_control', 'Đi tiếp đi robot', 'resume_robot', 'resume'),
        _item('N058', 'mission_control', 'Thôi hủy chuyến giúp mình', 'cancel_robot', 'cancel', path='rule_based'),
        _item('N059', 'mission_control', 'Mình không đi nữa đâu', 'cancel_robot', 'cancel', path='rule_based'),
        _item('N060', 'mission_control', 'Hủy nhiệm vụ hiện tại đi', 'cancel_robot', 'cancel', path='rule_based'),
        _item('N061', 'mission_control', 'Đổi sang cổng B3 giúp mình', 'replace_target', 'replace', 'gate_b3', 'gate'),
        _item('N062', 'mission_control', 'Chuyển sang quầy thông tin nhé', 'replace_target', 'replace', 'info_desk', 'info'),
        _item('N063', 'mission_control', 'Đổi điểm đến sang cổng B1', 'replace_target', 'replace', 'gate_b1', 'gate'),
        _item('N064', 'mission_control', 'Thay đổi điểm đến sang nhà vệ sinh', 'replace_target', 'replace', 'toilet_1', 'toilet'),
        _item('N065', 'mission_control', 'Đổi hướng sang quầy làm thủ tục', 'replace_target', 'replace', 'checkin', 'checkin'),
        _item('N066', 'mission_control', 'Chúng ta đã tới chưa robot', 'ask_status', 'status'),
        _item('N067', 'mission_control', 'Sắp tới nơi chưa bạn ơi', 'ask_status', 'status'),
        _item('N068', 'mission_control', 'Còn bao xa nữa thì đến', 'ask_status', 'status'),
        _item('N069', 'mission_control', 'Bạn đang dẫn mình đi đâu vậy', 'ask_status', 'status'),
        _item('N070', 'mission_control', 'Đang đi đâu thế robot', 'ask_status', 'status'),
        _item('N071', 'mission_control', 'Cho mình biết trạng thái chuyến đi hiện tại', 'ask_status', 'status'),
        _item('N072', 'mission_control', 'Hướng dẫn sử dụng robot thế nào', 'capability', 'help'),

        # --- Family 5: negation_and_multi (14) ---
        _item('N073', 'negation_and_multi', 'Đừng hủy chuyến đi này nhé', 'negated_cancel', None, path='rule_based'),
        _item('N074', 'negation_and_multi', 'Không hủy nhiệm vụ đâu bạn', 'negated_cancel', None, path='rule_based'),
        _item('N075', 'negation_and_multi', 'Đừng đổi sang cổng B3 nhé', 'negated_replace', None, path='rule_based'),
        _item('N076', 'negation_and_multi', 'Không cần đổi điểm đến nữa', 'negated_replace', None, path='rule_based'),
        _item('N077', 'negation_and_multi', 'Đừng đi tiếp vội nhé', 'negated_resume', None, path='rule_based'),
        _item('N078', 'negation_and_multi', 'Không tiếp tục lúc này đâu', 'negated_resume', None, path='rule_based'),
        _item('N079', 'negation_and_multi', 'Đừng tạm dừng ở đây nhé', 'negated_pause', None, path='rule_based'),
        _item('N080', 'negation_and_multi', 'Không dừng lại giữa đường đâu', 'negated_pause', None, path='rule_based'),
        _item('N081', 'negation_and_multi', 'Đừng đưa tôi ra cổng B2', 'negated_nav', None, path='rule_based'),
        _item('N082', 'negation_and_multi', 'Ngừng dẫn tôi đến cổng B3', 'negated_nav', None, path='rule_based'),
        _item('N083', 'negation_and_multi', 'Không muốn đến quầy thông tin', 'negated_nav', None, path='rule_based'),
        _item('N084', 'negation_and_multi', 'Dẫn tôi đến cổng B1 hay cổng B3', 'ambiguous_target', None, path='rule_based'),
        _item('N085', 'negation_and_multi', 'Đi quầy thông tin hoặc nhà vệ sinh', 'ambiguous_target', None, path='rule_based'),
        _item('N086', 'negation_and_multi', 'Cổng B2 hay quầy làm thủ tục gần hơn', 'ambiguous_target', None, path='rule_based'),

        # --- Family 6: info_social (10) ---
        _item('N087', 'info_social', 'Chào buổi sáng bạn robot', 'greeting', None),
        _item('N088', 'info_social', 'Chào bạn mình cần hỗ trợ', 'greeting', None),
        _item('N089', 'info_social', 'Cảm ơn robot nhiều nhé', 'thanks', None),
        _item('N090', 'info_social', 'Cám ơn bạn rất nhiều ạ', 'thanks', None),
        _item('N091', 'info_social', 'Chào tạm biệt bạn nhé', 'goodbye', None),
        _item('N092', 'info_social', 'Hẹn gặp lại vào chuyến bay sau', 'goodbye', None),
        _item('N093', 'info_social', 'Mật khẩu wifi miễn phí là gì', 'ask_wifi', None),
        _item('N094', 'info_social', 'Ở đây có chỗ sạc pin không bạn', 'ask_charging', None),
        _item('N095', 'info_social', 'Giờ mở cửa của sân bay thế nào', 'ask_hours', None),
        _item('N096', 'info_social', 'Xem giờ hiện tại giúp tôi với', 'ask_time', None),

        # --- Family 7: confusing_and_general_oos (24) ---
        _item('N097', 'confusing_oos', 'Giá vé máy bay đi Đà Nẵng bao nhiêu', 'unknown', None),
        _item('N098', 'confusing_oos', 'Hành lý xách tay được mang mấy cân', 'unknown', None),
        _item('N099', 'confusing_oos', 'Huy chương vàng năm nay thuộc về ai', 'unknown', None),
        _item('N100', 'confusing_oos', 'Cổng trường đại học đóng cửa lúc nào', 'unknown', None),
        _item('N101', 'confusing_oos', 'Pin laptop này dùng được bao lâu', 'unknown', None),
        _item('N102', 'confusing_oos', 'Chuyến tàu hỏa đi Sài Gòn chạy mấy tiếng', 'unknown', None),
        _item('N103', 'confusing_oos', 'Đổi mật khẩu điện thoại bằng cách nào', 'unknown', None),
        _item('N104', 'confusing_oos', 'Thủ tục xin visa du lịch gồm giấy tờ gì', 'unknown', None),
        _item('N105', 'confusing_oos', 'Tỷ giá ngoại tệ hôm nay tăng hay giảm', 'unknown', None),
        _item('N106', 'confusing_oos', 'Tiếp viên hàng không mặc đồng phục màu gì', 'unknown', None),
        _item('N107', 'confusing_oos', 'Quán phở ngon nhất Hà Nội ở quận nào', 'unknown', None),
        _item('N108', 'confusing_oos', 'Sạc dự phòng dung lượng lớn có mang lên tàu bay được không', 'unknown', None),
        _item('N109', 'general_oos', 'Ngày mai trời có mưa to không', 'unknown', None),
        _item('N110', 'general_oos', 'Kể tên các hành tinh trong hệ mặt trời', 'unknown', None),
        _item('N111', 'general_oos', 'Bánh mì Việt Nam nổi tiếng ở đâu', 'unknown', None),
        _item('N112', 'general_oos', 'Bạn có thích nghe nhạc cổ điển không', 'unknown', None),
        _item('N113', 'general_oos', 'Mùa thu ở Nhật Bản vào tháng mấy', 'unknown', None),
        _item('N114', 'general_oos', 'Cách nấu bún bò Huế ngon tại nhà', 'unknown', None),
        _item('N115', 'general_oos', 'Bộ phim đoạt giải Oscar năm ngoái tên gì', 'unknown', None),
        _item('N116', 'general_oos', 'Tốc độ ánh sáng trong chân không là bao nhiêu', 'unknown', None),
        _item('N117', 'general_oos', 'Đọc giúp tôi một bài thơ lục bát', 'unknown', None),
        _item('N118', 'general_oos', 'Xe điện chạy được bao nhiêu cây số mỗi lần nạp', 'unknown', None),
        _item('N119', 'general_oos', 'Hôm nay giá vàng miếng SJC thế nào', 'unknown', None),
        _item('N120', 'general_oos', 'Làm thế nào để học lập trình Python nhanh', 'unknown', None),
    ]
    return rows


def main():
    with open(os.path.join(SCRIPT_DIR, 'dataset_voice_23intents.json'), 'r', encoding='utf-8') as f:
        d_main = json.load(f)['items']
    with open(os.path.join(SCRIPT_DIR, 'dataset_real_22_10_c7.json'), 'r', encoding='utf-8') as f:
        d_real = json.load(f)['items']

    existing_norms = {clean(x['text']) for x in d_main} | {clean(x['text']) for x in d_real}
    v2_items = build_independent_v2()

    # Verify strict 0 internal duplicates and 0 overlap with dev/test/real_80
    seen_v2 = set()
    overlaps = []
    for it in v2_items:
        n = clean(it['text'])
        assert n not in seen_v2, f"Internal duplicate in v2: {it['id']} {it['text']}"
        seen_v2.add(n)
        if n in existing_norms:
            overlaps.append((it['id'], it['text']))
    assert len(overlaps) == 0, f"Overlap with existing datasets: {overlaps}"

    with open(V2_PATH, 'w', encoding='utf-8') as f:
        json.dump({
            'metadata': {
                'name': 'dataset_independent_v2',
                'description': 'Tập đánh giá độc lập mới gồm 120 câu văn bản tự xây dựng theo 7 họ câu cho bản đồ thật 22_10_c7 (places.json). Đã xác minh 0 câu trùng sau chuẩn hóa với dev/test (364 câu) và tập kiểm tra 22_10_c7 cũ (80 câu). Không dùng để dò tham số.',
                'catalog': 'config/places.json (22_10_c7)',
                'count': len(v2_items),
                'overlap_with_dev_test_real80': 0,
                'evidence_type': 'offline_text_independent_eval',
            },
            'items': v2_items,
        }, f, ensure_ascii=False, indent=2)

    dev_items = [x for x in d_main if x['split'] == 'dev']
    test_items = [x for x in d_main if x['split'] == 'test']

    # Evaluate ACTUAL production NluEngine (no subclass!)
    eng_sim = NluEngine(INTENTS_PATH, PLACES_SIM_PATH)
    eng_real = NluEngine(INTENTS_PATH, PLACES_REAL_PATH)

    def run_eval(eng, items):
        timings = []
        recs = []
        for it in items:
            t0 = time.perf_counter()
            pr = eng.process(it['text'])
            timings.append((time.perf_counter() - t0) * 1e6)
            recs.append((it, pr))
        m_all = rss.compute_metrics(recs, timings)
        errs = []
        for it, pr in recs:
            ok = (
                pr['intent'] in it['acceptable_intents']
                and pr['action'] == it['expected_action']
                and pr['target'] == it['expected_target']
                and pr['category'] == it['expected_category']
            )
            if not ok:
                errs.append({
                    'id': it['id'],
                    'bucket': it['bucket'],
                    'text': it['text'],
                    'expected': [it['expected_intent'], it['expected_action'], it['expected_target'], it['expected_category']],
                    'predicted': [pr['intent'], pr['action'], pr['target'], pr['category'], round(pr['score'], 2)],
                })
        return {'metrics': m_all, 'errors': errs}

    res_dev = run_eval(eng_sim, dev_items)
    res_test = run_eval(eng_sim, test_items)
    res_real80 = run_eval(eng_real, d_real)
    res_v2 = run_eval(eng_real, v2_items)

    # 4 real logged Whisper samples
    whisper_eval = []
    for w in rss.REAL_WHISPER_LOGGED_SAMPLES:
        pr = eng_real.process(w['text'])
        whisper_eval.append({
            'source': w['source'],
            'text': w['text'],
            'expected': [w['expected_intent'], w['expected_action']],
            'predicted': [pr['intent'], pr['action'], round(pr['score'], 2)],
            'ok': pr['intent'] == w['expected_intent'] and pr['action'] == w['expected_action'],
        })

    # 10 user-requested sentences detailed analysis on production NluEngine
    ten_specs = [
        ('Nộp hành lý ký gửi ở chỗ nào?', 'sim'),
        ('Chúng ta đã tới chưa bạn?', 'sim'),
        ('Đang đi đâu đấy robot?', 'sim'),
        ('Tôi muốn đến cổng B3.', 'real'),
        ('Cổng A bốn ở chỗ nào?', 'sim'),
        ('Cổng bê một ở đâu vậy bạn?', 'real'),
        ('Cổng B3 nằm ở đâu?', 'real'),
        ('Đưa tôi tới bàn thông tin.', 'real'),
        ('Bạn làm được gì?', 'real'),
        ('Cảm ơn bạn đã dẫn đường.', 'real'),
    ]
    ten_analysis = []
    for txt, mode in ten_specs:
        eng = eng_real if mode == 'real' else eng_sim
        norm = clean(txt)
        delex = delexicalize_gate_codes(txt)
        cw = intent_content_words(txt)
        sw = [w for w in delex.split() if w in STOPWORDS]
        weights = {w: round(eng._word_weight(w), 4) for w in cw}
        top_intents = []
        for idx, it in enumerate(eng.cfg['intents']):
            base = eng._score_one(cw, it['_vocab'])
            mb = [kw for kw in it['_boost_norm'] if kw and re.search(r'\b' + re.escape(kw) + r'\b', norm)]
            L = max((len(kw.split()) for kw in mb), default=0)
            final = base + L * eng.boost_alpha
            if final > 0:
                top_intents.append({
                    'intent': it['name'],
                    'action': it.get('action'),
                    'base': round(base, 2),
                    'L': L,
                    'boosts': mb,
                    'final': round(final, 2),
                })
        top_intents.sort(key=lambda x: x['final'], reverse=True)
        pr = eng.process(txt)
        ten_analysis.append({
            'text': txt,
            'catalog': 'places.json' if mode == 'real' else 'places_sim.json',
            'norm': norm,
            'delex': delex,
            'content_words': cw,
            'removed_stopwords': sw,
            'weights': weights,
            'top_intents': top_intents[:4],
            'result': {
                'intent': pr['intent'],
                'action': pr['action'],
                'target': pr['target'],
                'score': round(pr['score'], 2),
            },
        })

    # Full 23-intent table for "Dẫn tôi đến cổng B1" on places.json (22_10_c7)
    b1_raw = 'Dẫn tôi đến cổng B1'
    b1_norm = clean(b1_raw)
    b1_delex = delexicalize_gate_codes(b1_raw)
    b1_cw = intent_content_words(b1_raw)
    b1_word_info = {}
    for w in b1_cw:
        in_ints = [it['name'] for it in eng_real.cfg['intents'] if w in it['_vocab']]
        b1_word_info[w] = {'df': len(in_ints), 'idf': round(eng_real._word_weight(w), 6), 'intents': in_ints}
    b1_23 = []
    for idx, it in enumerate(eng_real.cfg['intents']):
        base = eng_real._score_one(b1_cw, it['_vocab'])
        mb = [kw for kw in it['_boost_norm'] if kw and re.search(r'\b' + re.escape(kw) + r'\b', b1_norm)]
        L = max((len(kw.split()) for kw in mb), default=0)
        b1_23.append({
            'index': idx,
            'intent': it['name'],
            'action': it.get('action'),
            'matched_words': [w for w in b1_cw if w in it['_vocab']],
            'base_score': round(base, 2),
            'matched_boosts': mb,
            'L': L,
            'final_score': round(base + L * eng_real.boost_alpha, 2),
        })
    b1_result = eng_real.process(b1_raw)

    summary = {
        'production_config': {
            'formula': 'S_new = S_base + 20 * L',
            'boost_alpha': eng_real.boost_alpha,
            'threshold': eng_real.threshold,
            'priority_enabled': False,
            'tie_break_rule': 'deterministic_config_order_index',
        },
        'dev_254': res_dev,
        'test_110': res_test,
        'real_80_functional_22_10_c7': res_real80,
        'independent_v2_120_22_10_c7': res_v2,
        'real_whisper_4': whisper_eval,
        'ten_sentences_analysis': ten_analysis,
        'b1_23_intents_places_json': {
            'raw': b1_raw,
            'norm': b1_norm,
            'delex': b1_delex,
            'content_words': b1_cw,
            'word_info': b1_word_info,
            'total_weight': round(sum(eng_real._word_weight(w) for w in b1_cw), 6),
            'intents_23': b1_23,
            'result': b1_result,
        },
    }
    with open(OUT_PATH, 'w', encoding='utf-8') as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    print("=== PRODUCTION NluEngine EVALUATION SUMMARY ===")
    for k in ('dev_254', 'test_110', 'real_80_functional_22_10_c7', 'independent_v2_120_22_10_c7'):
        m = summary[k]['metrics']
        print(
            f"  {k:28s}: exact={m['exact_match_acc']:5.2f}% valid={m['valid_exact_acc']:5.2f}% "
            f"act={m['action_acc']:5.2f}% tgt={m['target_acc']:5.2f}% oosR={m['oos_rejection_rate']:5.2f}% "
            f"farOOS={m['far_oos']:5.2f}% wm={m['wrong_motion_action_count']} wi={m['wrong_info_action_count']} "
            f"(errors={len(summary[k]['errors'])})"
        )
    print("\n=== INDEPENDENT_V2 ERRORS (ZERO TUNING!) ===")
    for e in summary['independent_v2_120_22_10_c7']['errors']:
        print(f"  {e['id']} [{e['bucket']}] '{e['text']}' exp={e['expected']} got={e['predicted']}")
    print("\n=== 10 SENTENCES FINAL RESULTS ===")
    for t in ten_analysis:
        print(f"  [{t['catalog']:15s}] '{t['text']:32s}' -> {t['result']} | cw={t['content_words']}")
    print("\n=== B1 FULL 23 INTENTS (NON-ZERO + SUMMARY) ===")
    print("  word_info:", b1_word_info)
    for row in b1_23:
        if row['final_score'] > 0:
            print(f"  #{row['index']:2d} {row['intent']:20s} act={str(row['action']):9s} base={row['base_score']:6.2f} L={row['L']} final={row['final_score']:6.2f} mw={row['matched_words']} mb={row['matched_boosts']}")


if __name__ == '__main__':
    main()
