#!/usr/bin/env python3
"""
Unit tests cho lõi NLU tiếng Việt của airport_robot_voice.
Chạy độc lập bằng pytest hoặc python3.
"""

import json
import os
import unicodedata
import pytest

from airport_robot_voice import nlu as nlu_module
from airport_robot_voice.nlu import (
    NluEngine,
    clean,
    content_words,
    expand_spoken_codes,
    normalize,
    strip_tones,
    tokenize,
)


@pytest.fixture(scope="module")
def engine():
    # Tìm file config từ thư mục config của package
    cur_dir = os.path.dirname(os.path.abspath(__file__))
    pkg_dir = os.path.dirname(cur_dir)
    cfg_dir = os.path.join(pkg_dir, 'config')

    intents_file = os.path.join(cfg_dir, 'intents.json')
    # Bộ test NLU mô phỏng dùng danh mục places_sim.json (bản đồ thật 22_10_c7 được test riêng ở test_places_22_10_c7.py)
    places_file = os.path.join(cfg_dir, 'places_sim.json')
    return NluEngine(intents_file, places_file)


class TestNluBasicAndGates:
    def test_gate_a3_navigation(self, engine):
        r = engine.process("Dẫn tôi đến cổng A3")
        assert r['action'] == 'navigate'
        assert r['target'] == 'gate_a3'
        assert r['is_valid_target'] is True

    def test_gate_location_triggers_navigation(self, engine):
        # Đặc tả 5.1 & 5.2: Hỏi vị trí của địa điểm hợp lệ chuyển sang dẫn đường
        r = engine.process("Cổng A3 ở đâu")
        assert r['action'] == 'navigate'
        assert r['target'] == 'gate_a3'

        r2 = engine.process("Cổng a ba ở chỗ nào")
        assert r2['action'] == 'navigate'
        assert r2['target'] == 'gate_a3'

    def test_spoken_code_variants(self, engine):
        # Bê hai -> gate_b2
        r = engine.process("Cho tôi tới cổng bê hai")
        assert r['action'] == 'navigate'
        assert r['target'] == 'gate_b2'

        # Cổng số mười lăm -> gate_15
        r2 = engine.process("Cổng số mười lăm ở đâu")
        assert r2['action'] == 'navigate'
        assert r2['target'] == 'gate_15'

        # A bốn / a tư -> gate_a4
        r3 = engine.process("Dẫn tôi tới cổng a tư")
        assert r3['action'] == 'navigate'
        assert r3['target'] == 'gate_a4'

    def test_nonexistent_gate_detected(self, engine):
        # Mã cổng không tồn tại -> báo lỗi trước khi phát lệnh
        r = engine.process("Dẫn tôi đến cổng A99")
        assert r['action'] is None
        assert r['intent'] == 'place_not_found'
        assert "A99" in r['text'] or "chưa có" in r['text']

    def test_word_boundary_prevents_partial_match(self, engine):
        # A123 không được cắt thành A12
        r = engine.process("Dẫn tôi đến cổng A123")
        assert r['target'] != 'gate_a1'
        assert r['target'] != 'gate_a2'
        assert r['action'] is None

    def test_alias_a1_does_not_match_a10(self, engine):
        r = engine.process("Dẫn tôi đến cổng A10")
        assert r['target'] != 'gate_a1'


class TestCategoriesAndPlaces:
    def test_checkin_navigation(self, engine):
        r = engine.process("Cho tôi tới quầy check-in")
        assert r['action'] == 'navigate'
        assert r['target'] == 'checkin'

    def test_toilet_category(self, engine):
        # Nhà vệ sinh thuộc nhóm category
        r = engine.process("Dẫn tôi đến nhà vệ sinh")
        assert r['action'] == 'navigate'
        assert r['category'] == 'toilet'
        assert r['selection_policy'] == 'shortest_path'

    def test_specific_toilet(self, engine):
        # Chỉ định rõ sảnh A
        r = engine.process("Dẫn tôi đến nhà vệ sinh sảnh A")
        assert r['action'] == 'navigate'
        assert r['target'] == 'toilet_1'


class TestNegationsAndControls:
    def test_negated_navigation(self, engine):
        # Đừng dẫn tôi -> không phát sinh lệnh dẫn đường
        r = engine.process("Đừng dẫn tôi đến cổng A1")
        assert r['action'] is None
        assert r['intent'] == 'negated_nav'

    def test_cancel_phrases(self, engine):
        r = engine.process("Không cần nữa")
        assert r['action'] == 'cancel'

        r2 = engine.process("Hủy chuyến đi giúp tôi")
        assert r2['action'] == 'cancel'

    def test_negated_pause_not_triggering_pause(self, engine):
        # "không dừng lại" không được biến thành pause
        r = engine.process("Không dừng lại nhé robot")
        assert r['action'] != 'pause'

    def test_pause_commands(self, engine):
        r = engine.process("Dừng lại")
        assert r['action'] == 'pause'

        r2 = engine.process("Chờ tôi một chút")
        assert r2['action'] == 'pause'

    def test_resume_commands(self, engine):
        r = engine.process("Đi tiếp nào")
        assert r['action'] == 'resume'


class TestAmbiguityAndMissing:
    def test_ambiguous_multiple_destinations(self, engine):
        # Nhiều đích trong một câu -> báo yêu cầu chưa rõ ràng
        r = engine.process("Dẫn tôi đến cổng A1 hay A2")
        assert r['action'] is None
        assert r['intent'] == 'ambiguous_target'

    def test_missing_destination(self, engine):
        # Dẫn tôi đến... không có đích -> kết thúc lượt, không pending
        r = engine.process("Dẫn tôi đến")
        assert r['action'] is None
        assert r['intent'] == 'missing_destination'


class TestOfflineInformation:
    def test_wifi_query(self, engine):
        r = engine.process("Wifi sân bay tên gì")
        assert r['action'] is None
        assert "Airport-Free-WiFi" in r['text']

    def test_charging_query(self, engine):
        r = engine.process("Có chỗ sạc điện thoại không")
        assert r['action'] is None
        assert "sạc" in r['text'].lower()

    def test_hours_query(self, engine):
        r = engine.process("Sân bay mở cửa mấy giờ")
        assert r['action'] is None
        assert "24/7" in r['text']

    def test_greetings_and_thanks(self, engine):
        r = engine.process("Xin chào robot")
        assert r['intent'] == 'greeting'
        assert r['action'] is None

        r2 = engine.process("Cảm ơn bạn nhiều")
        assert r2['intent'] == 'thanks'
        assert r2['action'] is None

    def test_status_query(self, engine):
        r = engine.process("Bạn đang dẫn tôi đi đâu đấy")
        assert r['action'] == 'status'

    def test_out_of_scope(self, engine):
        r = engine.process("Hôm nay thời tiết thế nào bạn ơi")
        assert r['intent'] == 'unknown'
        assert r['action'] is None


class TestUnicodeAndNoDiacritics:
    def test_decomposed_unicode(self, engine):
        nfd_text = unicodedata.normalize('NFD', "Dẫn tôi đến cổng A3")
        r = engine.process(nfd_text)
        assert r['action'] == 'navigate'
        assert r['target'] == 'gate_a3'

    def test_no_diacritics_input(self, engine):
        # Sau chuẩn hóa bỏ 5 dấu thanh và giữ chữ cái tiếng Việt (â, ă, ê, ô, ơ, ư, đ)
        r = engine.process("dân tôi đên công a3")
        assert r['action'] == 'navigate'
        assert r['target'] == 'gate_a3'

        # Từ mượn quốc tế không dấu vẫn khớp chính xác với ngưỡng 80
        r2 = engine.process("toilet o dau")
        assert r2['action'] == 'navigate'
        assert r2['category'] == 'toilet'

        # Văn bản ASCII thuần thiếu cả chữ cái phụ (â/ê/ô/đ) không vượt ngưỡng 80 vì không duy trì bộ từ vựng ASCII riêng
        r_ascii = engine.process("dan toi den cong a3")
        assert r_ascii['intent'] == 'unknown'
        assert r_ascii['action'] is None


class TestNluReplaceDestination:
    def test_replace_gate_phrases(self, engine):
        for phrase in [
            "đổi sang cổng A4",
            "đổi điểm đến sang cổng A4",
            "chuyển sang cổng A4",
            "đổi đích sang cổng a4",
            "đổi lộ trình sang cổng A4"
        ]:
            r = engine.process(phrase)
            assert r['action'] == 'replace', f"Failed on '{phrase}': action={r.get('action')}"
            assert r['target'] == 'gate_a4', f"Failed on '{phrase}': target={r.get('target')}"
            assert r['is_valid_target'] is True
            assert 'Đã đổi lộ trình' in r['text']

    def test_replace_category_phrases(self, engine):
        for phrase in ["đổi sang nhà vệ sinh", "chuyển sang nhà vệ sinh", "đổi điểm đến sang nhà vệ sinh"]:
            r = engine.process(phrase)
            assert r['action'] == 'replace', f"Failed on '{phrase}': action={r.get('action')}"
            assert r['category'] == 'toilet', f"Failed on '{phrase}': category={r.get('category')}"
            assert r['is_valid_target'] is True
            assert 'Đã đổi lộ trình' in r['text']

    def test_replace_nonexistent_gate(self, engine):
        r = engine.process("đổi sang cổng A99")
        assert r['intent'] == 'place_not_found'
        assert r['action'] is None

    def test_replace_missing_destination(self, engine):
        r = engine.process("đổi sang")
        assert r['intent'] == 'missing_destination'
        assert r['action'] is None

    def test_all_seven_replace_prefixes(self, engine):
        phrases = [
            "đổi sang cổng B2",
            "đổi điểm đến sang cổng A4",
            "chuyển sang cổng B2",
            "đổi đích sang cổng A4",
            "đổi hướng sang cổng A4",
            "đổi lộ trình sang cổng A4",
            "thay đổi điểm đến sang cổng A4",
        ]
        for phrase in phrases:
            r = engine.process(phrase)
            assert r['action'] == 'replace', f"Expected replace for '{phrase}', got {r}"
            assert r['intent'] == 'replace_target'
            assert r['is_valid_target'] is True


class TestUnifiedNormalizationAndNoAsciiPath:
    def test_required_normalization_examples(self):
        cases = [
            ("Dẫn tôi đến cổng A3!", "dân tôi đên công a3"),
            ("Đừng dẫn tôi", "đưng dân tôi"),
            ("Dừng lại", "dưng lai"),
            ("Cổng bê một", "công bê môt"),
            ("Đổi sang cổng B2", "đôi sang công b2"),
        ]
        for raw, expected in cases:
            assert clean(raw) == expected
            assert clean(unicodedata.normalize('NFD', raw)) == expected

    def test_unicode_nfc_nfd_case_punctuation_whitespace(self):
        raw_nfc = "  DẪN   tôi, đến — cổng_A3?!  "
        raw_nfd = unicodedata.normalize('NFD', raw_nfc)
        assert clean(raw_nfc) == "dân tôi đên công a3"
        assert clean(raw_nfd) == "dân tôi đên công a3"
        assert normalize("  Xin   Chào!!!  ") == "xin chào"

    def test_all_five_tones_stripped_and_seven_vietnamese_letters_preserved(self):
        groups = {
            'a': 'aàáảãạAÀÁẢÃẠ',
            'ă': 'ăằắẳẵặĂẰẮẲẴẶ',
            'â': 'âầấẩẫậÂẦẤẨẪẬ',
            'e': 'eèéẻẽẹEÈÉẺẼẸ',
            'ê': 'êềếểễệÊỀẾỂỄỆ',
            'i': 'iìíỉĩịIÌÍỈĨỊ',
            'o': 'oòóỏõọOÒÓỎÕỌ',
            'ô': 'ôồốổỗộÔỒỐỔỖỘ',
            'ơ': 'ơờớởỡợƠỜỚỞỠỢ',
            'u': 'uùúủũụUÙÚỦŨỤ',
            'ư': 'ưừứửữựƯỪỨỬỮỰ',
            'y': 'yỳýỷỹỵYỲÝỶỸỴ',
            'đ': 'đĐ',
        }
        for expected, chars in groups.items():
            for ch in chars:
                assert strip_tones(ch.lower()) == expected
                assert clean(ch) == expected
                assert clean(unicodedata.normalize('NFD', ch)) == expected

    def test_empty_punctuation_and_stopwords_only(self, engine):
        assert clean("") == ""
        assert clean("   \t\n  ") == ""
        assert clean("!!! ... ??? --- ___") == ""
        assert engine.process("") is None
        assert engine.process("   ") is None

        r_punct = engine.process("!!! ... ???")
        assert r_punct['intent'] == 'unknown'
        assert r_punct['action'] is None
        assert r_punct['score'] < engine.threshold

        # Câu chỉ chứa stopwords -> content_words rỗng -> điểm 0 < ngưỡng -> unknown
        assert content_words("tôi muốn đến với bạn") == []
        r_stop = engine.process("tôi muốn đến với bạn")
        assert r_stop['intent'] == 'unknown'
        assert r_stop['action'] is None
        assert r_stop['score'] == 0.0

    def test_ascii_only_symbols_and_caches_removed(self, engine):
        removed_module_symbols = [
            'strip_all',
            'clean_ascii',
            'is_accented',
            'STOPWORDS_ASCII',
            'tokenize_ascii',
            'content_words_ascii',
        ]
        for sym in removed_module_symbols:
            assert not hasattr(nlu_module, sym), f"Removed symbol still present: {sym}"

        assert not hasattr(engine, 'idf_ascii')
        for it in engine.cfg['intents']:
            assert '_vocab_ascii' not in it
            assert '_boost_ascii' not in it
            assert '_vocab' in it
            assert '_boost_norm' in it

    def test_partial_accented_and_unaccented_without_dedicated_ascii_mode(self, engine):
        # Câu có dấu không đầy đủ vẫn nhận diện được bằng quy tắc chung
        r_partial = engine.process("dẫn tôi den cổng A3")
        assert r_partial['action'] == 'navigate'
        assert r_partial['target'] == 'gate_a3'
        assert r_partial['raw'] == "dẫn tôi den cổng A3"

        # Câu không dấu không còn bảng từ vựng ASCII riêng: không đủ từ khóa -> unknown
        r_unaccented = engine.process("dua toi den quay thong tin")
        assert r_unaccented['intent'] == 'unknown'
        assert r_unaccented['action'] is None


class TestUnifiedNluBusinessAndRegressions:
    def test_all_required_business_utterances_sim(self, engine):
        # Kiểm tra đầy đủ 17 câu yêu cầu cốt lõi trên danh mục mô phỏng
        assert engine.process("Dẫn tôi đến cổng A3")['target'] == 'gate_a3'
        assert engine.process("Dẫn tôi đến cổng bê một")['target'] == 'gate_b1'
        r_where = engine.process("Cổng A3 ở đâu?")
        assert r_where['action'] == 'navigate' and r_where['target'] == 'gate_a3'

        r_neg_b1 = engine.process("Đừng dẫn tôi đến cổng B1")
        assert r_neg_b1['intent'] == 'negated_nav' and r_neg_b1['action'] is None

        assert engine.process("Dừng lại")['action'] == 'pause'

        r_neg_pause = engine.process("Không dừng lại")
        assert r_neg_pause['intent'] == 'negated_pause' and r_neg_pause['action'] is None

        assert engine.process("Không cần nữa")['action'] == 'cancel'

        r_cho = engine.process("Cho tôi đến cổng B1")
        assert r_cho['action'] == 'navigate' and r_cho['target'] == 'gate_b1'

        assert engine.process("Chờ tôi")['action'] == 'pause'

        r_cho_neg = engine.process("Chớ dẫn tôi đến cổng B1")
        assert r_cho_neg['intent'] == 'negated_nav' and r_cho_neg['action'] is None

        r_ambig = engine.process("Dẫn tôi đến cổng A3 hoặc A4")
        assert r_ambig['intent'] == 'ambiguous_target' and r_ambig['action'] is None

        r_miss = engine.process("Dẫn tôi đến")
        assert r_miss['intent'] == 'missing_destination' and r_miss['action'] is None

        r_not_found = engine.process("Dẫn tôi đến cổng A99")
        assert r_not_found['intent'] == 'place_not_found' and r_not_found['action'] is None

        r_rep_a4 = engine.process("Đổi điểm đến sang cổng A4")
        assert r_rep_a4['action'] == 'replace' and r_rep_a4['target'] == 'gate_a4'

        r_rep_b2 = engine.process("Đổi sang cổng B2")
        assert r_rep_b2['action'] == 'replace' and r_rep_b2['target'] == 'gate_b2'

        r_toilet = engine.process("Dẫn tôi đến nhà vệ sinh")
        assert r_toilet['action'] == 'navigate' and r_toilet['category'] == 'toilet'

        assert engine.process("Hủy chuyến")['action'] == 'cancel'

    def test_dung_vs_dung_and_cho_tone_collisions(self, engine):
        # "đừng" -> "đưng" khác "dừng" -> "dưng"
        assert clean("đừng") == "đưng"
        assert clean("dừng") == "dưng"
        assert engine.process("Đừng dừng lại")['intent'] == 'negated_pause'
        assert engine.process("Dừng lại")['action'] == 'pause'

        # "cho" khác "chớ"/"chờ" ("chơ")
        assert clean("cho") == "cho"
        assert clean("chớ") == "chơ"
        assert clean("chờ") == "chơ"
        assert engine.process("Cho tôi đến cổng B1")['action'] == 'navigate'
        assert engine.process("Chờ tôi")['action'] == 'pause'
        assert engine.process("Chờ đã")['action'] == 'pause'

        # Trường hợp trùng sau khi bỏ dấu thanh ("chớ"/"chờ" -> "chơ"): xử lý thận trọng, không phát lệnh điều hướng/pause
        r_cho_dan = engine.process("Chờ dẫn tôi đến cổng B1")
        assert r_cho_dan['intent'] == 'negated_nav' and r_cho_dan['action'] is None
        r_cho_dung = engine.process("Chớ dừng lại")
        assert r_cho_dung['intent'] == 'negated_pause' and r_cho_dung['action'] is None
        r_cho_dung2 = engine.process("Chờ dừng lại")
        assert r_cho_dung2['intent'] == 'negated_pause' and r_cho_dung2['action'] is None

    def test_spoken_code_expansion_does_not_corrupt_regular_words(self, engine):
        # "từ" không bị biến thành "4", "để" không bị biến thành "d", "bay" không bị biến thành "7", "không" không bị biến thành "0"
        assert expand_spoken_codes("Từ cổng B1 đến quầy thông tin") == "tư công b1 đên quây thông tin"
        assert expand_spoken_codes("Để tôi suy nghĩ một chút") == "đê tôi suy nghi môt chut"
        assert expand_spoken_codes("Cổng máy bay ở đâu") == "công may bay ơ đâu"
        assert expand_spoken_codes("À không cần nữa") == "a không cân nưa"
        assert expand_spoken_codes("Tôi muốn đi từ đây đến cổng A3") == "tôi muôn đi tư đây đên công a3"

        # Câu bình thường không bị trích xuất nhầm thành mã cổng giả
        assert engine.extract_all_targets("Để tôi suy nghĩ một chút") == []
        assert engine.extract_all_targets("Cổng máy bay ở đâu") == []
        r_from = engine.process("Tôi muốn đi từ đây đến cổng A3")
        assert r_from['action'] == 'navigate' and r_from['target'] == 'gate_a3'

    def test_repeated_same_target_and_specific_with_category(self, engine):
        # Một đích lặp lại nhiều lần không được báo ambiguous
        r_rep = engine.process("Dẫn tôi đến cổng A3 nhé, cổng A3")
        assert r_rep['action'] == 'navigate'
        assert r_rep['target'] == 'gate_a3'
        assert r_rep['intent'] != 'ambiguous_target'

        # Địa điểm cụ thể xuất hiện cùng danh mục cha -> ưu tiên điểm cụ thể
        r_spec = engine.process("Dẫn tôi đến nhà vệ sinh, cụ thể là nhà vệ sinh sảnh A")
        assert r_spec['action'] == 'navigate'
        assert r_spec['target'] == 'toilet_1'
        assert r_spec['intent'] != 'ambiguous_target'

    def test_raw_text_preserved_and_a3_score_consistency(self, engine):
        raw = "  Dẫn tôi đến cổng A3!  "
        r = engine.process(raw)
        assert r['raw'] == "Dẫn tôi đến cổng A3!"
        assert r['intent'] == 'guide_me'
        assert r['score'] == pytest.approx(160.0)
        assert content_words(raw) == ['dân', 'công', 'a3']
        assert engine.threshold == pytest.approx(80.0)
        assert engine.boost_alpha == pytest.approx(20.0)
        assert not hasattr(engine, 'priority_margin')
        assert all('priority' not in it for it in engine.cfg['intents'])

    def test_status_queries_never_trigger_resume_and_gate_delex(self, engine):
        # Câu hỏi trạng thái chuyến đi tuyệt đối không được nhận thành lệnh resume
        for q in [
            "Chúng ta đã tới chưa bạn?",
            "Đang đi đâu đấy robot?",
            "Bạn đang dẫn tôi đi đâu đấy?",
            "Sắp tới chưa?",
            "Còn bao xa nữa?",
        ]:
            r = engine.process(q)
            assert r['action'] != 'resume', f"Status query '{q}' must NEVER trigger resume, got {r}"
            assert r['action'] == 'status', f"Expected status for '{q}', got {r}"

        # Các biến thể cổng không nằm trong câu mẫu intents.json vẫn đạt ngưỡng 80 nhờ chuẩn hóa slot _gate_
        for q, expected_target in [
            ("Tôi muốn đến cổng B3.", "gate_b3"),
            ("Cổng B3 nằm ở đâu?", "gate_b3"),
            ("Cổng bê một ở đâu vậy bạn?", "gate_b1"),
            ("Đưa tôi tới bàn thông tin.", "info_desk"),
        ]:
            cur_dir = os.path.dirname(os.path.abspath(__file__))
            cfg_dir = os.path.join(os.path.dirname(cur_dir), 'config')
            real_engine = NluEngine(os.path.join(cfg_dir, 'intents.json'), os.path.join(cfg_dir, 'places.json'))
            r = real_engine.process(q)
            assert r['action'] == 'navigate', f"Expected navigate for '{q}', got {r}"
            assert r['target'] == expected_target, f"Expected {expected_target} for '{q}', got {r}"

        # Bạn làm được gì -> help
        r_help = engine.process("Bạn làm được gì?")
        assert r_help['intent'] == 'capability'
        assert r_help['action'] == 'help'

    def test_real_catalog_22_10_c7_isolated(self):
        cur_dir = os.path.dirname(os.path.abspath(__file__))
        cfg_dir = os.path.join(os.path.dirname(cur_dir), 'config')
        real_engine = NluEngine(
            os.path.join(cfg_dir, 'intents.json'),
            os.path.join(cfg_dir, 'places.json'),
        )
        # Các điểm có trên 22_10_c7
        assert real_engine.process("Dẫn tôi đến cổng bê một")['target'] == 'gate_b1'
        assert real_engine.process("Đổi sang cổng B2")['action'] == 'replace'
        assert real_engine.process("Đổi sang cổng B2")['target'] == 'gate_b2'
        assert real_engine.process("Dẫn tôi đến quầy thông tin")['target'] == 'info_desk'
        assert real_engine.process("Dẫn tôi đến quầy làm thủ tục")['target'] == 'checkin'
        # Gọi nhóm nhà vệ sinh -> category toilet + shortest_path; gọi đích cụ thể -> toilet_1 + direct
        r_toilet_grp = real_engine.process("Dẫn tôi đến nhà vệ sinh")
        assert r_toilet_grp['action'] == 'navigate'
        assert r_toilet_grp['target'] is None
        assert r_toilet_grp['category'] == 'toilet'
        assert r_toilet_grp['selection_policy'] == 'shortest_path'
        r_wc = real_engine.process("WC ở đâu")
        assert r_wc['action'] == 'navigate'
        assert r_wc['target'] is None
        assert r_wc['category'] == 'toilet'
        assert r_wc['selection_policy'] == 'shortest_path'
        r_toilet_1 = real_engine.process("Dẫn tôi đến nhà vệ sinh 1")
        assert r_toilet_1['action'] == 'navigate'
        assert r_toilet_1['target'] == 'toilet_1'
        assert r_toilet_1['selection_policy'] == 'direct'
        r_toilet_2 = real_engine.process("Dẫn tôi đến nhà vệ sinh 2")
        assert r_toilet_2['action'] == 'navigate'
        assert r_toilet_2['target'] == 'toilet_2'
        assert r_toilet_2['selection_policy'] == 'direct'
        assert real_engine.process("Khu ăn uống ở đâu")['target'] == 'food_court'
        assert real_engine.process("Băng chuyền hành lý ở đâu")['target'] == 'baggage'
        assert real_engine.process("Cửa an ninh ở đâu")['target'] == 'security'
        # Điểm chỉ có trên mô phỏng không được trộn vào 22_10_c7
        r_a3_real = real_engine.process("Dẫn tôi đến cổng A3")
        assert r_a3_real['intent'] == 'place_not_found'
        assert r_a3_real['action'] is None

    def test_category_disabled_and_unsupported_policy_in_nlu(self):
        cur_dir = os.path.dirname(os.path.abspath(__file__))
        cfg_dir = os.path.join(os.path.dirname(cur_dir), 'config')
        eng = NluEngine(
            os.path.join(cfg_dir, 'intents.json'),
            os.path.join(cfg_dir, 'places.json'),
        )
        # 1. Category bị tắt (enabled=False) -> không phát action navigate
        data_disabled = json.loads(json.dumps(eng.places_data))
        data_disabled['categories']['toilet']['enabled'] = False
        eng.reload_places(data_disabled)
        r_dis = eng.process("WC ở đâu")
        assert r_dis['intent'] == 'category_disabled'
        assert r_dis['action'] is None
        assert r_dis['selection_policy'] is None
        assert r_dis['is_valid_target'] is False

        # 2. Policy không được hỗ trợ -> báo rõ, không âm thầm dùng shortest_path
        data_bad_pol = json.loads(json.dumps(eng.places_data))
        data_bad_pol['categories']['toilet']['enabled'] = True
        data_bad_pol['categories']['toilet']['policy'] = 'nearest_euclidean'
        eng.reload_places(data_bad_pol)
        r_pol = eng.process("Nhà vệ sinh ở đâu")
        assert r_pol['intent'] == 'unsupported_category_policy'
        assert r_pol['action'] is None
        assert r_pol['selection_policy'] is None
        assert r_pol['is_valid_target'] is False
        assert r_pol['slots'].get('policy') == 'nearest_euclidean'

        # 3. Policy chuỗi rỗng -> cũng từ chối rõ
        data_empty_pol = json.loads(json.dumps(eng.places_data))
        data_empty_pol['categories']['toilet']['policy'] = ''
        eng.reload_places(data_empty_pol)
        r_empty = eng.process("Restroom ở đâu")
        assert r_empty['intent'] == 'unsupported_category_policy'
        assert r_empty['action'] is None
        assert r_empty['is_valid_target'] is False

    def test_missing_diacritics_negation_and_replace_regressions(self, engine):
        # Hồi quy 1: 'khong dung lai' và biến thể thiếu dấu từ Faster-Whisper không được thành pause
        for phrase in [
            "khong dung lai",
            "khong dừng lại",
            "không dung lại",
            "dung dung lai",
        ]:
            r = engine.process(phrase)
            assert r['intent'] == 'negated_pause', f"Expected negated_pause for '{phrase}', got {r}"
            assert r['action'] is None

        # Phủ định dẫn đường thiếu dấu và 'đừng đi tới' không được biến thành navigate
        for phrase in [
            "khong dẫn tôi đến cổng B1",
            "đừng dan tôi đến cổng B1",
            "dung dan toi den cong b1",
            "Đừng đi tới cổng B1",
            "khong di cong b1",
        ]:
            r = engine.process(phrase)
            assert r['intent'] == 'negated_nav', f"Expected negated_nav for '{phrase}', got {r}"
            assert r['action'] is None

        # Lệnh hủy thiếu dấu không bị bỏ sót
        for phrase in ["khong can nua", "huy chuyen", "khong đi nữa"]:
            r = engine.process(phrase)
            assert r['action'] == 'cancel', f"Expected cancel for '{phrase}', got {r}"

        # Bảo toàn câu khẳng định 'Cho đi tới...' / 'Dừng lại' không bị chặn nhầm bởi phủ định
        assert engine.process("Dừng lại")['action'] == 'pause'
        assert engine.process("Cho tôi đến cổng B1")['action'] == 'navigate'

        # Hồi quy 2: 'doi sang cong b2' và biến thể thiếu dấu không bị giáng từ replace thành navigate
        for phrase in [
            "doi sang cong b2",
            "doi sang cổng B2",
            "chuyen sang cổng B2",
            "đổi diem den sang cổng B2",
        ]:
            r = engine.process(phrase)
            assert r['action'] == 'replace', f"Expected replace for '{phrase}', got {r}"
            assert r['intent'] == 'replace_target'
            assert r['target'] == 'gate_b2'

        # Xác nhận vẫn không có bộ từ vựng/IDF ASCII riêng
        assert not hasattr(engine, 'idf_ascii')
        assert engine.process("dua toi den quay thong tin")['intent'] == 'unknown'

    def test_five_action_negations_and_affirmative_counterparts(self, engine):
        # 6 câu kiểm tra trực tiếp từ rà soát phủ định trên 819d7e2
        direct_cases = [
            ("Đừng đổi sang cổng B2.", "negated_replace"),
            ("Không đổi sang cổng B2.", "negated_replace"),
            ("Đừng hủy chuyến.", "negated_cancel"),
            ("Đừng tiếp tục.", "negated_resume"),
            ("Không muốn đến cổng A3.", "negated_nav"),
            ("Dừng dẫn tôi đến cổng A3.", "negated_nav"),
        ]
        for phrase, expected_intent in direct_cases:
            r = engine.process(phrase)
            assert r['action'] is None, f"Must not dispatch action for '{phrase}': {r}"
            assert r['intent'] == expected_intent, f"Unexpected intent for '{phrase}': {r}"
            assert r['is_valid_target'] is False
            assert 'xác nhận' in r['text'].lower()

        # Mở rộng kiểm tra phủ định cho đủ 5 hành động: cancel, replace, resume, pause, navigate
        extended_negations = [
            ("Không hủy chuyến", "negated_cancel"),
            ("Không hủy nhiệm vụ", "negated_cancel"),
            ("Đừng hủy", "negated_cancel"),
            ("Chớ hủy chuyến", "negated_cancel"),
            ("Không cần hủy chuyến", "negated_cancel"),
            ("Không đổi điểm đến sang cổng A4", "negated_replace"),
            ("Đừng chuyển sang cổng B2", "negated_replace"),
            ("Chớ đổi sang cổng B2", "negated_replace"),
            ("Thôi không đổi nữa", "negated_replace"),
            ("Không đổi lộ trình", "negated_replace"),
            ("Không cần đổi sang cổng B2", "negated_replace"),
            ("Không tiếp tục", "negated_resume"),
            ("Đừng đi tiếp", "negated_resume"),
            ("Không đi tiếp", "negated_resume"),
            ("Chớ đi tiếp", "negated_resume"),
            ("Đừng tạm dừng", "negated_pause"),
            ("Không tạm dừng", "negated_pause"),
            ("Không cần dừng lại", "negated_pause"),
            ("Đừng chờ tôi", "negated_pause"),
            ("Không đợi nữa", "negated_pause"),
            ("Không muốn đi cổng A3", "negated_nav"),
            ("Không muốn tới nhà vệ sinh", "negated_nav"),
            ("Không đến cổng B1", "negated_nav"),
            ("Đừng tới cổng B1", "negated_nav"),
            ("Không cần đến cổng A3", "negated_nav"),
            ("Đừng về trạm sạc", "negated_nav"),
            ("Không về trạm sạc", "negated_nav"),
            ("Dừng dẫn đường", "negated_nav"),
            ("Dừng đưa tôi đến cổng A3", "negated_nav"),
        ]
        for phrase, expected_intent in extended_negations:
            r = engine.process(phrase)
            assert r['action'] is None, f"Must not dispatch action for '{phrase}': {r}"
            assert r['intent'] == expected_intent, f"Unexpected intent for '{phrase}': {r}"

        # Đối chứng các câu khẳng định và câu chứa từ "không" hợp lệ (không bị chặn nhầm)
        affirmative_cases = [
            ("Không cần nữa", "cancel", None),
            ("Không đi nữa", "cancel", None),
            ("Thôi không đi nữa", "cancel", None),
            ("Không cần dẫn nữa", "cancel", None),
            ("Hủy chuyến", "cancel", None),
            ("Hủy", "cancel", None),
            ("Hủy nhiệm vụ", "cancel", None),
            ("Đổi sang cổng B2", "replace", "gate_b2"),
            ("Đổi điểm đến sang cổng A4", "replace", "gate_a4"),
            ("Chuyển sang cổng B2", "replace", "gate_b2"),
            ("Dừng lại", "pause", None),
            ("Đứng lại", "pause", None),
            ("Tạm dừng", "pause", None),
            ("Chờ tôi", "pause", None),
            ("Đi tiếp", "resume", None),
            ("Tiếp tục", "resume", None),
            ("Tiếp tục đi", "resume", None),
            ("Dẫn tôi đến cổng A3", "navigate", "gate_a3"),
            ("Cho tôi đến cổng B1", "navigate", "gate_b1"),
            ("Về trạm sạc", "navigate", "home"),
            ("Có wifi không", None, None),
            ("Có chỗ sạc điện thoại không", None, None),
            ("Sân bay có đóng cửa không", None, None),
            ("Có chỗ nào bán đồ ăn không", "navigate", "food_court"),
        ]
        for phrase, expected_action, expected_target in affirmative_cases:
            r = engine.process(phrase)
            assert r['action'] == expected_action, f"Regression on '{phrase}': {r}"
            if expected_target is not None:
                assert r['target'] == expected_target, f"Wrong target on '{phrase}': {r}"
