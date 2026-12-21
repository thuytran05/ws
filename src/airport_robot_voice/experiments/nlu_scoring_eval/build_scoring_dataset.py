#!/usr/bin/env python3
"""
build_scoring_dataset.py — Xây dựng hai bộ dữ liệu văn bản giọng nói tiếng Việt độc lập
cho Giai đoạn 2 (khảo sát công thức cộng điểm, ngưỡng chấp nhận và cơ chế priority trên NLU
đã loại bỏ SequenceMatcher):

1. dataset_voice_23intents.json (360 câu, danh mục places_sim.json để bao phủ đủ 23 ý định):
   - Chia group-aware cố định (SEED=2026): 250 câu dev (chọn tham số) + 110 câu test (đánh giá cuối).
   - Không tập trung vào lỗi gõ 1 ký tự; ưu tiên câu nói tự nhiên qua micro:
     * 23 ý định với nhiều cách diễn đạt tự nhiên (150 câu)
     * Điều khiển nhiệm vụ, đa đích, thiếu đích, điểm đến không tồn tại (40 câu)
     * Phủ định 5 nhóm hành động & câu chứa từ dễ gây nhận nhầm (70 câu)
     * Câu ngoài phạm vi hỗ trợ (100 câu)
2. dataset_real_22_10_c7.json (80 câu, danh mục thực tế config/places.json bản đồ 22_10_c7):
   - Chỉ sử dụng 6 điểm thật (gate_b1, gate_b2, gate_b3, info_desk, checkin, toilet_1),
     các lệnh điều khiển, hỏi thông tin offline, phủ định, điểm không tồn tại trên 22_10_c7 (như A3/A99),
     và các câu ngoài phạm vi dễ nhầm.

Mọi nhãn kỳ vọng được gán từ ý nghĩa câu và đặc tả nghiệp vụ, không lấy đầu ra NLU làm đáp án.
"""

import json
import os
import random
from collections import Counter, defaultdict

SEED = 2026
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, '..', '..'))
INTENTS_PATH = os.path.join(PKG_DIR, 'config', 'intents.json')
PLACES_SIM_PATH = os.path.join(PKG_DIR, 'config', 'places_sim.json')
PLACES_REAL_PATH = os.path.join(PKG_DIR, 'config', 'places.json')


def row(
    group_id,
    bucket,
    text,
    expected_intent,
    expected_action,
    expected_target=None,
    expected_category=None,
    processing_path="scoring",
    acceptable_intents=None,
    ambiguous_label=False,
    note="",
):
    acc = list(acceptable_intents) if acceptable_intents else [expected_intent]
    if expected_intent not in acc:
        acc.insert(0, expected_intent)
    return {
        "group_id": group_id,
        "bucket": bucket,
        "text": text,
        "processing_path": processing_path,
        "expected_intent": expected_intent,
        "acceptable_intents": acc,
        "expected_action": expected_action,
        "expected_target": expected_target,
        "expected_category": expected_category,
        "ambiguous_label": bool(ambiguous_label),
        "note": note,
    }


def build_23intent_items():
    items = []

    # =========================================================================
    # A. IN-DOMAIN 23 INTENTS (150 câu tự nhiên, phủ đều 23 ý định)
    # =========================================================================
    in_domain = [
        # 1. greeting (6)
        row("g_greet_1", "info_social", "Xin chào robot", "greeting", None),
        row("g_greet_2", "info_social", "Chào buổi sáng bạn nhé", "greeting", None),
        row("g_greet_3", "info_social", "Chào buổi chiều robot ơi", "greeting", None),
        row("g_greet_4", "info_social", "Alo bạn ơi", "greeting", None),
        row("g_greet_5", "info_social", "Hello chào bạn", "greeting", None),
        row("g_greet_6", "info_social", "Ê robot giúp tôi chút", "greeting", None),
        # 2. thanks (6)
        row("g_thanks_1", "info_social", "Cảm ơn bạn rất nhiều", "thanks", None),
        row("g_thanks_2", "info_social", "Cám ơn robot nhé", "thanks", None),
        row("g_thanks_3", "info_social", "Cảm ơn bạn đã dẫn đường", "thanks", None,
            acceptable_intents=["thanks", "guide_me"], ambiguous_label=True,
            note="Có cụm 'dẫn đường' nhưng nghĩa là lời cảm ơn"),
        row("g_thanks_4", "info_social", "Thank you nhiều lắm", "thanks", None),
        row("g_thanks_5", "info_social", "Thanks bạn nha", "thanks", None),
        row("g_thanks_6", "info_social", "Cảm ơn nhiều ạ", "thanks", None),
        # 3. goodbye (6)
        row("g_bye_1", "info_social", "Tạm biệt robot nhé", "goodbye", None),
        row("g_bye_2", "info_social", "Chào tạm biệt bạn", "goodbye", None),
        row("g_bye_3", "info_social", "Hẹn gặp lại nhé", "goodbye", None),
        row("g_bye_4", "info_social", "Bye bye bạn", "goodbye", None),
        row("g_bye_5", "info_social", "Thôi nhé tôi đi đây", "goodbye", None),
        row("g_bye_6", "info_social", "Vậy thôi đủ rồi nhé", "goodbye", None),
        # 4. capability (6)
        row("g_cap_1", "info_social", "Bạn làm được những việc gì", "capability", "help"),
        row("g_cap_2", "info_social", "Robot giúp được gì cho hành khách", "capability", "help"),
        row("g_cap_3", "info_social", "Hướng dẫn tôi cách sử dụng robot", "capability", "help"),
        row("g_cap_4", "info_social", "Tôi có thể hỏi bạn những gì vậy", "capability", "help"),
        row("g_cap_5", "info_social", "Cách sử dụng bạn như thế nào", "capability", "help"),
        row("g_cap_6", "info_social", "Robot biết làm gì nào", "capability", "help"),
        # 5. ask_gate_location (10)
        row("g_gate_1", "location_query", "Cổng A1 ở đâu vậy", "ask_gate_location", "navigate", "gate_a1", "gate",
            acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        row("g_gate_2", "location_query", "Cổng A2 nằm chỗ nào", "ask_gate_location", "navigate", "gate_a2", "gate",
            acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        row("g_gate_3", "location_query", "Cổng A3 ở đâu ạ", "ask_gate_location", "navigate", "gate_a3", "gate",
            acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        row("g_gate_4", "location_query", "Cổng a bốn ở chỗ nào", "ask_gate_location", "navigate", "gate_a4", "gate",
            acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        row("g_gate_5", "location_query", "Cổng bê một ở đâu vậy bạn", "ask_gate_location", "navigate", "gate_b1", "gate",
            acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        row("g_gate_6", "location_query", "Cổng B2 chỗ nào thế", "ask_gate_location", "navigate", "gate_b2", "gate"),
        row("g_gate_7", "location_query", "Cổng số mười lăm ở đâu", "ask_gate_location", "navigate", "gate_15", "gate"),
        row("g_gate_8", "location_query", "Cổng khởi hành A3 nằm ở đâu", "ask_gate_location", "navigate", "gate_a3", "gate",
            acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        row("g_gate_9", "location_query", "Cổng boarding B1 ở chỗ nào", "ask_gate_location", "navigate", "gate_b1", "gate",
            acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        row("g_gate_10", "location_query", "Cửa ra máy bay B2 ở đâu vậy", "ask_gate_location", "navigate", "gate_b2", "gate"),
        # 6. ask_checkin (7)
        row("g_chk_1", "location_query", "Quầy làm thủ tục ở đâu vậy", "ask_checkin", "navigate", "checkin", "checkin"),
        row("g_chk_2", "location_query", "Cho hỏi chỗ check in ở đâu", "ask_checkin", "navigate", "checkin", "checkin"),
        row("g_chk_3", "location_query", "Quầy vé hàng không chỗ nào ạ", "ask_checkin", "navigate", "checkin", "checkin"),
        row("g_chk_4", "location_query", "Tôi cần làm thủ tục lên máy bay ở đâu", "ask_checkin", "navigate", "checkin", "checkin"),
        row("g_chk_5", "location_query", "Khu vực quầy thủ tục nằm ở đâu", "ask_checkin", "navigate", "checkin", "checkin"),
        row("g_chk_6", "location_query", "Nộp hành lý ký gửi ở chỗ nào", "ask_checkin", "navigate", "checkin", "checkin",
            acceptable_intents=["ask_checkin", "ask_baggage"], ambiguous_label=True),
        row("g_chk_7", "location_query", "Tôi muốn đi check in", "ask_checkin", "navigate", "checkin", "checkin",
            acceptable_intents=["ask_checkin", "guide_me"], ambiguous_label=True),
        # 7. ask_toilet (7)
        row("g_wc_1", "location_query", "Nhà vệ sinh ở đâu ạ", "ask_toilet", "navigate", None, "toilet"),
        row("g_wc_2", "location_query", "Cho tôi hỏi toilet ở chỗ nào", "ask_toilet", "navigate", None, "toilet"),
        row("g_wc_3", "location_query", "Phòng vệ sinh gần nhất ở đâu", "ask_toilet", "navigate", None, "toilet"),
        row("g_wc_4", "location_query", "Restroom nằm ở đâu vậy", "ask_toilet", "navigate", None, "toilet"),
        row("g_wc_5", "location_query", "Tôi muốn đi vệ sinh quá", "ask_toilet", "navigate", None, "toilet",
            acceptable_intents=["ask_toilet", "guide_me"], ambiguous_label=True),
        row("g_wc_6", "location_query", "Chỗ nào có wc vậy bạn", "ask_toilet", "navigate", None, "toilet"),
        row("g_wc_7", "location_query", "Nhà vệ sinh nữ ở đâu", "ask_toilet", "navigate", None, "toilet"),
        # 8. ask_food (6)
        row("g_food_1", "location_query", "Khu ăn uống ở đâu vậy bạn", "ask_food", "navigate", "food_court", "food"),
        row("g_food_2", "location_query", "Tôi đói bụng quá có chỗ nào ăn không", "ask_food", "navigate", "food_court", "food"),
        row("g_food_3", "location_query", "Quán cà phê gần đây ở chỗ nào", "ask_food", "navigate", "food_court", "food"),
        row("g_food_4", "location_query", "Khu food court ở đâu ạ", "ask_food", "navigate", "food_court", "food"),
        row("g_food_5", "location_query", "Tôi khát nước muốn mua đồ uống", "ask_food", "navigate", "food_court", "food"),
        row("g_food_6", "location_query", "Nhà hàng trong nhà ga ở đâu", "ask_food", "navigate", "food_court", "food"),
        # 9. ask_baggage (6)
        row("g_bag_1", "location_query", "Băng chuyền hành lý ở đâu vậy", "ask_baggage", "navigate", "baggage", "baggage"),
        row("g_bag_2", "location_query", "Chỗ nhận hành lý ký gửi ở đâu", "ask_baggage", "navigate", "baggage", "baggage"),
        row("g_bag_3", "location_query", "Khu vực trả hành lý nằm ở đâu", "ask_baggage", "navigate", "baggage", "baggage"),
        row("g_bag_4", "location_query", "Tôi cần lấy vali của tôi ở đâu", "ask_baggage", "navigate", "baggage", "baggage"),
        row("g_bag_5", "location_query", "Baggage claim chỗ nào bạn", "ask_baggage", "navigate", "baggage", "baggage"),
        row("g_bag_6", "location_query", "Đi lấy hành lý ở khu nào", "ask_baggage", "navigate", "baggage", "baggage"),
        # 10. ask_info_desk (6)
        row("g_info_1", "location_query", "Quầy thông tin ở đâu vậy ạ", "ask_info_desk", "navigate", "info_desk", "info"),
        row("g_info_2", "location_query", "Quầy hỗ trợ hành khách chỗ nào", "ask_info_desk", "navigate", "info_desk", "info"),
        row("g_info_3", "location_query", "Tôi cần gặp nhân viên sân bay", "ask_info_desk", "navigate", "info_desk", "info"),
        row("g_info_4", "location_query", "Information desk ở đâu vậy", "ask_info_desk", "navigate", "info_desk", "info"),
        row("g_info_5", "location_query", "Quầy trợ giúp nằm ở đâu", "ask_info_desk", "navigate", "info_desk", "info"),
        row("g_info_6", "location_query", "Chỗ nào có nhân viên sân bay hỗ trợ", "ask_info_desk", "navigate", "info_desk", "info"),
        # 11. ask_atm (6)
        row("g_atm_1", "location_query", "Cây ATM gần đây ở đâu", "ask_atm", "navigate", "atm", "service"),
        row("g_atm_2", "location_query", "Tôi muốn rút tiền mặt ở chỗ nào", "ask_atm", "navigate", "atm", "service"),
        row("g_atm_3", "location_query", "Quầy đổi ngoại tệ ở đâu ạ", "ask_atm", "navigate", "atm", "service"),
        row("g_atm_4", "location_query", "Chỗ nào đổi tiền đô la vậy bạn", "ask_atm", "navigate", "atm", "service"),
        row("g_atm_5", "location_query", "ATM nằm ở khu vực nào", "ask_atm", "navigate", "atm", "service"),
        row("g_atm_6", "location_query", "Đổi tiền ở đâu trong sân bay", "ask_atm", "navigate", "atm", "service"),
        # 12. ask_security (6)
        row("g_sec_1", "location_query", "Cửa an ninh ở đâu ạ", "ask_security", "navigate", "security", "security"),
        row("g_sec_2", "location_query", "Khu vực soi chiếu an ninh chỗ nào", "ask_security", "navigate", "security", "security"),
        row("g_sec_3", "location_query", "Kiểm tra an ninh đi lối nào vậy", "ask_security", "navigate", "security", "security"),
        row("g_sec_4", "location_query", "Tôi cần qua cửa an ninh", "ask_security", "navigate", "security", "security"),
        row("g_sec_5", "location_query", "Chỗ soi chiếu an ninh ở đâu", "ask_security", "navigate", "security", "security"),
        row("g_sec_6", "location_query", "Khu vực an ninh nằm ở đâu", "ask_security", "navigate", "security", "security"),
        # 13. guide_me (14)
        row("g_guide_1", "guide_request", "Dẫn tôi đến cổng B1", "guide_me", "navigate", "gate_b1", "gate"),
        row("g_guide_2", "guide_request", "Dẫn tôi đến cổng A3 nhé", "guide_me", "navigate", "gate_a3", "gate"),
        row("g_guide_3", "guide_request", "Đưa tôi tới cổng bê hai giúp tôi", "guide_me", "navigate", "gate_b2", "gate"),
        row("g_guide_4", "guide_request", "Chỉ đường cho tôi đến cổng a tư", "guide_me", "navigate", "gate_a4", "gate"),
        row("g_guide_5", "guide_request", "Dẫn đường giúp tôi tới cổng số 15", "guide_me", "navigate", "gate_15", "gate"),
        row("g_guide_6", "guide_request", "Đi cùng tôi tới quầy thông tin nhé", "guide_me", "navigate", "info_desk", "info",
            acceptable_intents=["guide_me", "ask_info_desk"], ambiguous_label=True),
        row("g_guide_7", "guide_request", "Dẫn tôi tới quầy làm thủ tục", "guide_me", "navigate", "checkin", "checkin",
            acceptable_intents=["guide_me", "ask_checkin"], ambiguous_label=True),
        row("g_guide_8", "guide_request", "Đưa tôi đến nhà vệ sinh", "guide_me", "navigate", None, "toilet",
            acceptable_intents=["guide_me", "ask_toilet"], ambiguous_label=True),
        row("g_guide_9", "guide_request", "Dẫn tôi đến nhà vệ sinh sảnh A", "guide_me", "navigate", "toilet_1", "toilet",
            acceptable_intents=["guide_me", "ask_toilet"], ambiguous_label=True),
        row("g_guide_10", "guide_request", "Đưa tôi tới nhà vệ sinh sảnh B", "guide_me", "navigate", "toilet_2", "toilet",
            acceptable_intents=["guide_me", "ask_toilet"], ambiguous_label=True),
        row("g_guide_11", "guide_request", "Cho tôi tới khu ăn uống", "guide_me", "navigate", "food_court", "food",
            acceptable_intents=["guide_me", "ask_food"], ambiguous_label=True),
        row("g_guide_12", "guide_request", "Dẫn tôi đi cây ATM", "guide_me", "navigate", "atm", "service",
            acceptable_intents=["guide_me", "ask_atm"], ambiguous_label=True),
        row("g_guide_13", "guide_request", "Làm ơn đưa tôi đến cửa an ninh", "guide_me", "navigate", "security", "security",
            acceptable_intents=["guide_me", "ask_security"], ambiguous_label=True),
        row("g_guide_14", "guide_request", "Cho tôi đi tới cổng A1", "guide_me", "navigate", "gate_a1", "gate"),
        # 14. pause_robot (6)
        row("g_pause_1", "mission_control", "Dừng lại đi bạn", "pause_robot", "pause"),
        row("g_pause_2", "mission_control", "Tạm dừng một chút nhé", "pause_robot", "pause"),
        row("g_pause_3", "mission_control", "Chờ tôi với robot", "pause_robot", "pause"),
        row("g_pause_4", "mission_control", "Đứng lại chút đã", "pause_robot", "pause"),
        row("g_pause_5", "mission_control", "Khoan đã đợi tôi chút", "pause_robot", "pause"),
        row("g_pause_6", "mission_control", "Chờ đã bạn ơi", "pause_robot", "pause"),
        # 15. resume_robot (6)
        row("g_resume_1", "mission_control", "Đi tiếp thôi bạn", "resume_robot", "resume"),
        row("g_resume_2", "mission_control", "Tiếp tục đi nào", "resume_robot", "resume"),
        row("g_resume_3", "mission_control", "Chúng ta đi tiếp nhé", "resume_robot", "resume"),
        row("g_resume_4", "mission_control", "Robot tiếp tục di chuyển đi", "resume_robot", "resume"),
        row("g_resume_5", "mission_control", "Đi tiếp đi bạn ơi", "resume_robot", "resume"),
        row("g_resume_6", "mission_control", "Tiếp tục nào", "resume_robot", "resume"),
        # 16. replace_target (8)
        row("g_rep_1", "mission_control", "Đổi sang cổng B2 nhé", "replace_target", "replace", "gate_b2", "gate"),
        row("g_rep_2", "mission_control", "Đổi điểm đến sang cổng A4", "replace_target", "replace", "gate_a4", "gate"),
        row("g_rep_3", "mission_control", "Chuyển sang quầy thông tin giúp tôi", "replace_target", "replace", "info_desk", "info"),
        row("g_rep_4", "mission_control", "Đổi lộ trình sang nhà vệ sinh", "replace_target", "replace", None, "toilet"),
        row("g_rep_5", "mission_control", "Thay đổi điểm đến sang quầy làm thủ tục", "replace_target", "replace", "checkin", "checkin"),
        row("g_rep_6", "mission_control", "Đổi đích sang cổng bê một", "replace_target", "replace", "gate_b1", "gate"),
        row("g_rep_7", "mission_control", "Đổi hướng sang khu ăn uống", "replace_target", "replace", "food_court", "food"),
        row("g_rep_8", "mission_control", "Chuyển sang cây ATM đi bạn", "replace_target", "replace", "atm", "service"),
        # 17. cancel_robot (6) - scoring-based cancels
        row("g_can_1", "mission_control", "Hủy đi bạn ơi", "cancel_robot", "cancel"),
        row("g_can_2", "mission_control", "Hủy giúp tôi với", "cancel_robot", "cancel"),
        row("g_can_3", "mission_control", "Thôi khỏi cần nhé", "cancel_robot", "cancel"),
        row("g_can_4", "mission_control", "Hủy luôn đi robot", "cancel_robot", "cancel"),
        row("g_can_5", "mission_control", "Hủy", "cancel_robot", "cancel"),
        row("g_can_6", "mission_control", "Thôi khỏi cần đi bạn", "cancel_robot", "cancel"),
        # 18. go_home (6)
        row("g_home_1", "guide_request", "Robot quay về trạm sạc đi", "go_home", "navigate", "home", "charging"),
        row("g_home_2", "guide_request", "Về vị trí sạc giúp tôi nhé", "go_home", "navigate", "home", "charging"),
        row("g_home_3", "guide_request", "Quay về chỗ cũ đi bạn", "go_home", "navigate", "home", "charging"),
        row("g_home_4", "guide_request", "Bạn về trạm đi nhé", "go_home", "navigate", "home", "charging"),
        row("g_home_5", "guide_request", "Quay về trạm sạc nghỉ đi", "go_home", "navigate", "home", "charging"),
        row("g_home_6", "guide_request", "Về chỗ cũ thôi robot", "go_home", "navigate", "home", "charging"),
        # 19. ask_status (6)
        row("g_stat_1", "mission_control", "Bạn đang dẫn tôi đi đâu vậy", "ask_status", "status"),
        row("g_stat_2", "mission_control", "Còn bao xa nữa thì tới", "ask_status", "status"),
        row("g_stat_3", "mission_control", "Chúng ta đã tới chưa bạn", "ask_status", "status"),
        row("g_stat_4", "mission_control", "Sắp tới nơi chưa vậy", "ask_status", "status"),
        row("g_stat_5", "mission_control", "Kiểm tra trạng thái chuyến đi giúp tôi", "ask_status", "status"),
        row("g_stat_6", "mission_control", "Đang đi đâu đấy robot", "ask_status", "status"),
        # 20. ask_wifi (6)
        row("g_wifi_1", "info_query", "Wifi sân bay tên là gì", "ask_wifi", None),
        row("g_wifi_2", "info_query", "Mật khẩu wifi ở đây là gì", "ask_wifi", None),
        row("g_wifi_3", "info_query", "Làm sao để kết nối wifi", "ask_wifi", None),
        row("g_wifi_4", "info_query", "Ở đây có wifi miễn phí không", "ask_wifi", None),
        row("g_wifi_5", "info_query", "Cho tôi hỏi thông tin wifi", "ask_wifi", None),
        row("g_wifi_6", "info_query", "Tên mạng wifi miễn phí là gì", "ask_wifi", None),
        # 21. ask_charging (6)
        row("g_chg_1", "info_query", "Chỗ sạc điện thoại ở đâu vậy", "ask_charging", None),
        row("g_chg_2", "info_query", "Ở đây có ổ cắm điện không", "ask_charging", None),
        row("g_chg_3", "info_query", "Tôi cần sạc pin điện thoại", "ask_charging", None),
        row("g_chg_4", "info_query", "Có chỗ nào sạc pin không bạn", "ask_charging", None),
        row("g_chg_5", "info_query", "Tìm chỗ sạc điện thoại giúp tôi", "ask_charging", None),
        row("g_chg_6", "info_query", "Khu vực sạc pin ở chỗ nào", "ask_charging", None),
        # 22. ask_hours (6)
        row("g_hrs_1", "info_query", "Sân bay mở cửa mấy giờ vậy", "ask_hours", None),
        row("g_hrs_2", "info_query", "Giờ mở cửa của dịch vụ là khi nào", "ask_hours", None),
        row("g_hrs_3", "info_query", "Sân bay có đóng cửa ban đêm không", "ask_hours", None),
        row("g_hrs_4", "info_query", "Khi nào các dịch vụ mở cửa", "ask_hours", None),
        row("g_hrs_5", "info_query", "Dịch vụ sân bay mở cửa mấy giờ", "ask_hours", None),
        row("g_hrs_6", "info_query", "Nhà ga đóng cửa lúc mấy giờ", "ask_hours", None),
        # 23. ask_time (6)
        row("g_time_1", "info_query", "Bây giờ là mấy giờ rồi", "ask_time", None),
        row("g_time_2", "info_query", "Cho tôi hỏi mấy giờ rồi bạn", "ask_time", None),
        row("g_time_3", "info_query", "Xem giờ hiện tại giúp tôi", "ask_time", None),
        row("g_time_4", "info_query", "Hiện tại đang là mấy giờ", "ask_time", None),
        row("g_time_5", "info_query", "Giờ hiện tại là bao nhiêu", "ask_time", None),
        row("g_time_6", "info_query", "Mấy giờ rồi robot ơi", "ask_time", None),
    ]
    assert len(in_domain) == 154, f"in_domain={len(in_domain)}"
    items.extend(in_domain)

    # =========================================================================
    # B. EDGE MISSION CASES: MULTI-DEST, MISSING-DEST, NOT-FOUND (40 câu)
    # =========================================================================
    edge_mission = [
        # Rule-based multi-dest (10)
        row("ed_m1", "edge_mission", "Dẫn tôi đến cổng A1 hay cổng A2", "ambiguous_target", None, processing_path="rule_based"),
        row("ed_m2", "edge_mission", "Đưa tôi tới cổng B1 hoặc B2", "ambiguous_target", None, processing_path="rule_based"),
        row("ed_m3", "edge_mission", "Đi quầy thông tin hay quầy làm thủ tục", "ambiguous_target", None, processing_path="rule_based"),
        row("ed_m4", "edge_mission", "Dẫn tôi đến cây ATM hoặc nhà vệ sinh", "ambiguous_target", None, processing_path="rule_based"),
        row("ed_m5", "edge_mission", "Đổi sang cổng A3 hoặc cổng A4", "ambiguous_target", None, processing_path="rule_based"),
        row("ed_m6", "edge_mission", "Cổng A1 hay cổng B1 gần hơn", "ambiguous_target", None, processing_path="rule_based"),
        row("ed_m7", "edge_mission", "Đưa tôi tới khu ăn uống hay băng chuyền hành lý", "ambiguous_target", None, processing_path="rule_based"),
        row("ed_m8", "edge_mission", "Đi cửa an ninh hoặc quầy thông tin", "ambiguous_target", None, processing_path="rule_based"),
        row("ed_m9", "edge_mission", "Chuyển sang cổng B1 hay cổng 15", "ambiguous_target", None, processing_path="rule_based"),
        row("ed_m10", "edge_mission", "Dẫn tôi đến cổng a ba hay bê hai", "ambiguous_target", None, processing_path="rule_based"),
        # Scoring missing-dest (15)
        row("ed_s1", "edge_mission", "Dẫn tôi đến", "missing_destination", None),
        row("ed_s2", "edge_mission", "Đưa tôi tới đó nhé", "missing_destination", None),
        row("ed_s3", "edge_mission", "Chỉ đường giúp tôi với", "missing_destination", None),
        row("ed_s4", "edge_mission", "Tôi muốn bạn dẫn đường", "missing_destination", None),
        row("ed_s5", "edge_mission", "Cổng ra máy bay ở đâu", "missing_destination", None),
        row("ed_s6", "edge_mission", "Cổng lên máy bay chỗ nào", "missing_destination", None),
        row("ed_s7", "edge_mission", "Cổng của tôi ở đâu vậy", "missing_destination", None),
        row("ed_s8", "edge_mission", "Tìm cổng khởi hành giúp tôi", "missing_destination", None),
        row("ed_s9", "edge_mission", "Đổi sang điểm khác đi", "missing_destination", None),
        row("ed_s10", "edge_mission", "Đổi điểm đến giúp tôi", "missing_destination", None),
        row("ed_s11", "edge_mission", "Thay đổi lộ trình đi bạn", "missing_destination", None),
        row("ed_s12", "edge_mission", "Tôi muốn đổi sang", "missing_destination", None),
        row("ed_s13", "edge_mission", "Chuyển sang chỗ khác nhé", "missing_destination", None),
        row("ed_s14", "edge_mission", "Bạn dẫn tôi đi được không", "missing_destination", None),
        row("ed_s15", "edge_mission", "Gate ở đâu vậy bạn", "missing_destination", None),
        # Scoring place-not-found (15)
        row("ed_nf1", "edge_mission", "Dẫn tôi đến cổng A99", "place_not_found", None),
        row("ed_nf2", "edge_mission", "Cổng B9 ở đâu vậy", "place_not_found", None),
        row("ed_nf3", "edge_mission", "Đưa tôi tới cổng C1", "place_not_found", None),
        row("ed_nf4", "edge_mission", "Dẫn tôi đến cổng D2 nhé", "place_not_found", None),
        row("ed_nf5", "edge_mission", "Cổng A10 ở chỗ nào", "place_not_found", None),
        row("ed_nf6", "edge_mission", "Dẫn tôi đến cổng A123", "place_not_found", None),
        row("ed_nf7", "edge_mission", "Cổng số 20 ở đâu", "place_not_found", None),
        row("ed_nf8", "edge_mission", "Đổi sang cổng A99 giúp tôi", "place_not_found", None),
        row("ed_nf9", "edge_mission", "Chuyển sang cổng B8 nhé", "place_not_found", None),
        row("ed_nf10", "edge_mission", "Cổng xê hai ở đâu ạ", "place_not_found", None),
        row("ed_nf11", "edge_mission", "Dẫn tôi đến cổng đê một", "place_not_found", None),
        row("ed_nf12", "edge_mission", "Cổng 99 chỗ nào thế", "place_not_found", None),
        row("ed_nf13", "edge_mission", "Đưa tôi đến cổng B3", "place_not_found", None, note="B3 không có trong places_sim.json"),
        row("ed_nf14", "edge_mission", "Cổng số mười ở đâu", "place_not_found", None),
        row("ed_nf15", "edge_mission", "Đổi lộ trình sang cổng C5", "place_not_found", None),
    ]
    assert len(edge_mission) == 40
    items.extend(edge_mission)

    # =========================================================================
    # C. NEGATIONS (RULE-BASED 30 câu) + CONFUSING / NEAR-COLLISION OOS (40 câu)
    # =========================================================================
    negations = [
        # Rule-based negations across all 5 actions (22)
        row("ng_01", "negation_rule", "Đừng dẫn tôi đến cổng B1", "negated_nav", None, processing_path="rule_based"),
        row("ng_02", "negation_rule", "Không dẫn tôi tới cổng A3", "negated_nav", None, processing_path="rule_based"),
        row("ng_03", "negation_rule", "Chớ dẫn tôi đến cổng B2", "negated_nav", None, processing_path="rule_based"),
        row("ng_04", "negation_rule", "Không muốn đến cổng A3", "negated_nav", None, processing_path="rule_based"),
        row("ng_05", "negation_rule", "Dừng dẫn tôi đến cổng A3", "negated_nav", None, processing_path="rule_based"),
        row("ng_06", "negation_rule", "Đừng đi tới nhà vệ sinh", "negated_nav", None, processing_path="rule_based"),
        row("ng_07", "negation_rule", "Không về trạm sạc đâu", "negated_nav", None, processing_path="rule_based"),
        row("ng_08", "negation_rule", "Đừng đổi sang cổng B2", "negated_replace", None, processing_path="rule_based"),
        row("ng_09", "negation_rule", "Không đổi sang cổng B2", "negated_replace", None, processing_path="rule_based"),
        row("ng_10", "negation_rule", "Đừng chuyển sang quầy thông tin", "negated_replace", None, processing_path="rule_based"),
        row("ng_11", "negation_rule", "Thôi không đổi nữa nhé", "negated_replace", None, processing_path="rule_based"),
        row("ng_12", "negation_rule", "Không đổi lộ trình đâu", "negated_replace", None, processing_path="rule_based"),
        row("ng_13", "negation_rule", "Đừng hủy chuyến nhé", "negated_cancel", None, processing_path="rule_based"),
        row("ng_14", "negation_rule", "Không hủy chuyến đâu", "negated_cancel", None, processing_path="rule_based"),
        row("ng_15", "negation_rule", "Không hủy nhiệm vụ nha", "negated_cancel", None, processing_path="rule_based"),
        row("ng_16", "negation_rule", "Đừng tiếp tục vội", "negated_resume", None, processing_path="rule_based"),
        row("ng_17", "negation_rule", "Không tiếp tục đi đâu", "negated_resume", None, processing_path="rule_based"),
        row("ng_18", "negation_rule", "Đừng đi tiếp nhé", "negated_resume", None, processing_path="rule_based"),
        row("ng_19", "negation_rule", "Không dừng lại nhé robot", "negated_pause", None, processing_path="rule_based"),
        row("ng_20", "negation_rule", "Đừng dừng lại ở đây", "negated_pause", None, processing_path="rule_based"),
        row("ng_21", "negation_rule", "Đừng tạm dừng bạn ơi", "negated_pause", None, processing_path="rule_based"),
        row("ng_22", "negation_rule", "Không cần dừng lại đâu", "negated_pause", None, processing_path="rule_based"),
        # Rule-based valid cancels (8)
        row("ng_23", "negation_rule", "Không cần nữa cảm ơn", "cancel_robot", "cancel", processing_path="rule_based"),
        row("ng_24", "negation_rule", "Không đi nữa đâu", "cancel_robot", "cancel", processing_path="rule_based"),
        row("ng_25", "negation_rule", "Thôi không đi nữa", "cancel_robot", "cancel", processing_path="rule_based"),
        row("ng_26", "negation_rule", "Hủy chuyến đi giúp tôi", "cancel_robot", "cancel", processing_path="rule_based"),
        row("ng_27", "negation_rule", "Hủy nhiệm vụ hiện tại", "cancel_robot", "cancel", processing_path="rule_based"),
        row("ng_28", "negation_rule", "Không cần dẫn nữa đâu", "cancel_robot", "cancel", processing_path="rule_based"),
        row("ng_29", "negation_rule", "Hủy chuyến ngay đi", "cancel_robot", "cancel", processing_path="rule_based"),
        row("ng_30", "negation_rule", "Thôi không đi nữa bạn ơi", "cancel_robot", "cancel", processing_path="rule_based"),
    ]
    assert len(negations) == 30
    items.extend(negations)

    # Confusing OOS (40 câu chứa từ dễ trùng với từ vựng/boost của intents.json nhưng NGOÀI PHẠM VI -> unknown!)
    confusing_oos_texts = [
        "Huy hiệu này đẹp thật đấy",
        "Kể cho tôi một câu chuyện cười đi",
        "Khách sạn nào gần đây giá rẻ",
        "Chính sách hoàn vé máy bay thế nào",
        "Giá vé đi Đà Nẵng bao nhiêu tiền",
        "Hãng hàng không nào ít bị trễ nhất",
        "Có khu vui chơi cho trẻ em không",
        "Thủ đô của nước Pháp là gì",
        "Chứng khoán hôm nay tăng hay giảm",
        "Bệnh viện gần đây nhất cách bao xa",
        "Trạm tàu điện ngầm cách đây bao xa",
        "Có dịch vụ gửi xe máy qua đêm không",
        "Tài xế đón khách ở cột số mấy",
        "Phim chiếu rạp cuối tuần này có gì hay",
        "Gương mặt tôi nhìn mệt quá",
        "Rừng cây xanh ngoài cửa sổ đẹp thật",
        "Đau lưng vì ngồi máy bay quá lâu",
        "Sông Hồng hôm nay nước lớn quá",
        "Hộ chiếu hết hạn có bay được không",
        "Khai báo hải quan điện tử làm sao",
        "Thủ tục xin visa du lịch Nhật Bản thế nào",
        "Chụp hình kỷ niệm ở sảnh được không",
        "Quay phim phong cảnh ở sân bay được không",
        "Kính mắt tôi bị mờ rồi",
        "Duy nhất một chuyến bay buổi tối thôi à",
        "Đúng giờ khởi hành chứ bạn",
        "Hạng thương gia có đặc quyền gì",
        "Chương trình khuyến mãi vé hôm nay có gì",
        "Tương lai ngành hàng không thế nào",
        "Phương án dự phòng khi thời tiết xấu là gì",
        "Khoang hành khách trên máy bay có rộng không",
        "Nghiêm túc quá vậy bạn ơi",
        "Trông trẻ hộ ở sân bay có dịch vụ không",
        "Mua sim điện thoại Việt Nam ở đâu rẻ",
        "Bưu điện gửi thư gần đây mở chưa",
        "Thuế hoàn tiền mua sắm làm thế nào",
        "Phòng khám y tế khẩn cấp ở tầng mấy",
        "Hôm nay thời tiết ngoài trời nóng lắm",
        "Cân nặng hành lý xách tay tối đa bao nhiêu ký",
        "Tôi quên điện thoại trên ghế chờ rồi",
    ]
    assert len(confusing_oos_texts) == 40
    for idx, txt in enumerate(confusing_oos_texts, 1):
        items.append(row(f"cf_{idx:02d}", "confusing_oos", txt, "unknown", None))

    # =========================================================================
    # D. GENERAL OUT-OF-SCOPE (100 câu ngoài phạm vi hỗ trợ -> unknown)
    # =========================================================================
    general_oos_texts = [
        "Hôm nay thời tiết Hà Nội thế nào",
        "Ngày mai trời có mưa không bạn",
        "Nhiệt độ ngoài trời bây giờ là bao nhiêu",
        "Chuyến bay VN215 có bị hoãn không",
        "Khi nào chuyến bay đi Sài Gòn cất cánh",
        "Máy bay từ Tokyo hạ cánh lúc mấy giờ",
        "Chuyến bay VJ120 bị delay bao lâu rồi",
        "Tỷ giá yên Nhật hôm nay bao nhiêu",
        "Một đô la Mỹ bằng bao nhiêu tiền Việt",
        "Giá vàng SJC sáng nay thế nào",
        "Đặt giúp tôi một chiếc taxi về trung tâm",
        "Gọi xe công nghệ đón ở sảnh nào",
        "Có xe buýt đi vào trung tâm thành phố không",
        "Đội tuyển Việt Nam tối nay mấy giờ đá",
        "Kết quả bóng đá ngoại hạng Anh hôm qua",
        "Tin tức thể thao mới nhất hôm nay",
        "Bạn tên là gì và bao nhiêu tuổi",
        "Ai là người chế tạo ra bạn thế",
        "Bạn có người yêu chưa vậy",
        "Hai cộng hai bằng mấy thế",
        "Một năm có bao nhiêu ngày",
        "Hát cho tôi nghe một bài hát đi",
        "Bật nhạc thư giãn lên giúp tôi",
        "Đọc thơ cho tôi nghe được không",
        "Gọi điện thoại cho gia đình giúp tôi",
        "Gửi tin nhắn báo vợ tôi đã hạ cánh",
        "Tôi bị mất hộ chiếu phải báo cho ai",
        "Làm lại thẻ căn cước công dân mất bao lâu",
        "Mang chất lỏng lên máy bay tối đa bao nhiêu ml",
        "Pin dự phòng dung lượng bao nhiêu được mang lên",
        "Có được mang dao nhỏ trong hành lý xách tay không",
        "Thuốc chống say máy bay mua loại nào tốt",
        "Hiệu thuốc tây gần nhất ở phố nào",
        "Cửa hàng miễn thuế bán nước hoa Pháp không",
        "Mua quà lưu niệm đặc sản Hà Nội gì ngon",
        "Đặt trước suất ăn chay trên chuyến bay thế nào",
        "Tích lũy dặm bay Bông Sen Vàng ra sao",
        "Đổi hạng ghế lên thương gia tốn bao nhiêu",
        "Khu vực hút thuốc nằm ở tầng mấy vậy",
        "Ghế massage thư giãn giá bao nhiêu một lượt",
        "Dịch vụ bọc màng co vali tốn bao nhiêu",
        "Gửi hành lý qua đêm ở sân bay giá bao nhiêu",
        "Dịch câu này sang tiếng Anh giúp tôi",
        "Viết giúp tôi một đoạn email xin nghỉ phép",
        "Lập trình Python nên học từ đâu",
        "Món phở bò Hà Nội nấu như thế nào",
        "Đặc sản miền Trung có những món gì ngon",
        "Du lịch Đà Lạt mùa nào đẹp nhất",
        "Sách nào hay về trí tuệ nhân tạo",
        "Chứng khoán Mỹ đêm qua đóng cửa ra sao",
        "Bitcoin hôm nay giá bao nhiêu đô",
        "Kẹt xe trên cầu Nhật Tân có nghiêm trọng không",
        "Bản đồ giao thông thành phố hôm nay thế nào",
        "Bãi đỗ ô tô dài ngày thu phí ra sao",
        "Thuê xe tự lái ở sân bay cần giấy tờ gì",
        "Bảo hiểm du lịch quốc tế hãng nào uy tín",
        "Thủ tục nhập cảnh Singapore cần điền gì",
        "Khách đi cùng trẻ sơ sinh có ưu tiên gì không",
        "Xe lăn hỗ trợ người cao tuổi đăng ký trước mấy tiếng",
        "Mang thú cưng lên máy bay cần giấy kiểm dịch gì",
        "Sân bay Nội Bài có mấy nhà ga hành khách",
        "Khoảng cách từ sân bay về hồ Hoàn Kiếm bao nhiêu cây",
        "Phòng chờ thương gia mở cho thẻ ngân hàng nào",
        "Thẻ tín dụng quốc tế nào miễn phí phòng chờ",
        "Nên đi biển Nha Trang hay Phú Quốc mùa này",
        "Thời tiết Đà Nẵng cuối tuần này có nắng không",
        "Múi giờ Luân Đôn lệch Việt Nam mấy tiếng",
        "Ổ cắm điện ở châu Âu dùng chân tròn hay dẹt",
        "Có cần khai báo khi mang hơn năm nghìn đô không",
        "Đồ lưu niệm bằng gỗ có bị cấm xuất cảnh không",
        "Tôi muốn khiếu nại nhân viên phục vụ mặt đất",
        "Làm sao để phản ánh chất lượng dịch vụ hãng bay",
        "Quầy thất lạc hành lý xử lý trong bao lâu",
        "Vali bị vỡ bánh xe có được bồi thường không",
        "Chuyến bay nối chuyến ngắn quá có kịp không",
        "Hành lý có được chuyển thẳng sang chuyến kế tiếp không",
        "Có phòng tắm vòi sen trong khu cách ly không",
        "Chỗ ngủ trưa ngắn hạn ở sân bay tính giá sao",
        "Nước nóng pha sữa cho em bé xin ở đâu",
        "Xe đẩy em bé có mang tới tận cửa máy bay không",
        "Màn hình giải trí trên máy bay có phim Việt không",
        "Tai nghe bluetooth có dùng được lúc cất cánh không",
        "Chế độ máy bay trên điện thoại bật lúc nào",
        "Bưu kiện quốc tế gửi hãng chuyển phát nào nhanh",
        "Lịch nghỉ lễ quốc khánh năm nay mấy ngày",
        "Giá xăng dầu trong nước tuần này tăng hay giảm",
        "Lãi suất gửi tiết kiệm ngân hàng nào cao nhất",
        "Cấu hình máy tính nào chạy tốt học sâu",
        "Robot này nặng bao nhiêu kilôgam",
        "Pin của robot chạy liên tục được mấy tiếng",
        "Tốc độ tối đa của robot là bao nhiêu mét một giây",
        "Bạn dùng cảm biến LiDAR hãng nào vậy",
        "Camera phía sau của bạn độ phân giải bao nhiêu",
        "Hôm nay tâm trạng của bạn thế nào",
        "Bạn có thích làm việc ở sân bay không",
        "Trời tối rồi bạn có buồn ngủ không",
        "Chúc bạn một ngày làm việc thật hiệu quả",
        "Abcxyz lảm nhảm thử nghiệm tín hiệu nhiễu",
        "Một hai ba bốn năm sáu bảy tám chín",
        "Alo thử micro kiểm tra âm thanh phòng thí nghiệm",
    ]
    assert len(general_oos_texts) == 100
    for idx, txt in enumerate(general_oos_texts, 1):
        items.append(row(f"oos_{idx:03d}", "out_of_scope", txt, "unknown", None))

    assert len(items) == 364, f"Expected 364 items, got {len(items)}"
    return items


def build_real_22_10_c7_items():
    """80 câu giọng nói bám sát danh mục thực tế places.json (bản đồ 22_10_c7):
    6 điểm thật: gate_b1, gate_b2, gate_b3, info_desk, checkin, toilet_1.
    """
    items = [
        # 6 điểm thật (24 câu: dẫn đường + hỏi vị trí + cách đọc mã cổng)
        row("r_b1_1", "real_navigate", "Dẫn tôi đến cổng B1", "guide_me", "navigate", "gate_b1", "gate"),
        row("r_b1_2", "real_navigate", "Đưa tôi tới cổng bê một", "guide_me", "navigate", "gate_b1", "gate"),
        row("r_b1_3", "real_navigate", "Cổng B1 ở đâu vậy bạn", "ask_gate_location", "navigate", "gate_b1", "gate",
            acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        row("r_b1_4", "real_navigate", "Cho tôi đến cổng B1", "guide_me", "navigate", "gate_b1", "gate"),
        row("r_b2_1", "real_navigate", "Dẫn tôi đến cổng B2", "guide_me", "navigate", "gate_b2", "gate"),
        row("r_b2_2", "real_navigate", "Đưa tôi tới cổng bê hai nhé", "guide_me", "navigate", "gate_b2", "gate"),
        row("r_b2_3", "real_navigate", "Cổng B2 ở chỗ nào ạ", "ask_gate_location", "navigate", "gate_b2", "gate"),
        row("r_b2_4", "real_navigate", "Cho tôi tới cổng B2", "guide_me", "navigate", "gate_b2", "gate"),
        row("r_b3_1", "real_navigate", "Dẫn tôi đến cổng B3", "guide_me", "navigate", "gate_b3", "gate"),
        row("r_b3_2", "real_navigate", "Đưa tôi tới cổng bê ba", "guide_me", "navigate", "gate_b3", "gate"),
        row("r_b3_3", "real_navigate", "Tôi muốn đến cổng B3", "guide_me", "navigate", "gate_b3", "gate",
            acceptable_intents=["guide_me", "ask_gate_location"], ambiguous_label=True),
        row("r_b3_4", "real_navigate", "Cổng B3 nằm ở đâu", "ask_gate_location", "navigate", "gate_b3", "gate",
            acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        row("r_inf_1", "real_navigate", "Dẫn tôi đến quầy thông tin", "guide_me", "navigate", "info_desk", "info",
            acceptable_intents=["guide_me", "ask_info_desk"], ambiguous_label=True),
        row("r_inf_2", "real_navigate", "Quầy thông tin ở đâu vậy", "ask_info_desk", "navigate", "info_desk", "info"),
        row("r_inf_3", "real_navigate", "Quầy hỗ trợ chỗ nào ạ", "ask_info_desk", "navigate", "info_desk", "info"),
        row("r_inf_4", "real_navigate", "Đưa tôi tới bàn thông tin", "guide_me", "navigate", "info_desk", "info",
            acceptable_intents=["guide_me", "ask_info_desk"], ambiguous_label=True),
        row("r_chk_1", "real_navigate", "Tôi muốn làm thủ tục", "ask_checkin", "navigate", "checkin", "checkin"),
        row("r_chk_2", "real_navigate", "Dẫn tôi đến quầy làm thủ tục", "guide_me", "navigate", "checkin", "checkin",
            acceptable_intents=["guide_me", "ask_checkin"], ambiguous_label=True),
        row("r_chk_3", "real_navigate", "Quầy check in ở đâu vậy", "ask_checkin", "navigate", "checkin", "checkin"),
        row("r_chk_4", "real_navigate", "Quầy vé nằm chỗ nào", "ask_checkin", "navigate", "checkin", "checkin"),
        row("r_wc_1", "real_navigate", "Đưa tôi đến nhà vệ sinh", "guide_me", "navigate", "toilet_1", "toilet",
            acceptable_intents=["guide_me", "ask_toilet"], ambiguous_label=True),
        row("r_wc_2", "real_navigate", "Nhà vệ sinh ở đâu ạ", "ask_toilet", "navigate", "toilet_1", "toilet"),
        row("r_wc_3", "real_navigate", "Cho tôi hỏi toilet ở chỗ nào", "ask_toilet", "navigate", "toilet_1", "toilet"),
        row("r_wc_4", "real_navigate", "Phòng vệ sinh ở đâu vậy", "ask_toilet", "navigate", "toilet_1", "toilet"),
        # Điều khiển & đổi đích trên 22_10_c7 (16 câu)
        row("r_rep_1", "real_control", "Đổi sang cổng B2", "replace_target", "replace", "gate_b2", "gate"),
        row("r_rep_2", "real_control", "Đổi điểm đến sang cổng B3", "replace_target", "replace", "gate_b3", "gate"),
        row("r_rep_3", "real_control", "Chuyển sang quầy thông tin", "replace_target", "replace", "info_desk", "info"),
        row("r_rep_4", "real_control", "Đổi lộ trình sang nhà vệ sinh", "replace_target", "replace", "toilet_1", "toilet"),
        row("r_rep_5", "real_control", "Đổi sang quầy làm thủ tục", "replace_target", "replace", "checkin", "checkin"),
        row("r_p_1", "real_control", "Dừng lại", "pause_robot", "pause"),
        row("r_p_2", "real_control", "Tạm dừng một chút", "pause_robot", "pause"),
        row("r_p_3", "real_control", "Chờ tôi", "pause_robot", "pause"),
        row("r_r_1", "real_control", "Đi tiếp", "resume_robot", "resume"),
        row("r_r_2", "real_control", "Tiếp tục", "resume_robot", "resume"),
        row("r_c_1", "real_control", "Hủy chuyến", "cancel_robot", "cancel", processing_path="rule_based"),
        row("r_c_2", "real_control", "Không cần nữa", "cancel_robot", "cancel", processing_path="rule_based"),
        row("r_c_3", "real_control", "Hủy đi", "cancel_robot", "cancel"),
        row("r_st_1", "real_control", "Còn bao xa nữa", "ask_status", "status"),
        row("r_st_2", "real_control", "Bạn đang dẫn tôi đi đâu", "ask_status", "status"),
        row("r_hlp_1", "real_control", "Bạn làm được gì", "capability", "help"),
        # Phủ định trên 22_10_c7 (10 câu)
        row("r_neg_1", "real_negation", "Đừng dẫn tôi đến cổng B1", "negated_nav", None, processing_path="rule_based"),
        row("r_neg_2", "real_negation", "Không muốn đến cổng B2", "negated_nav", None, processing_path="rule_based"),
        row("r_neg_3", "real_negation", "Dừng dẫn tôi đến cổng B1", "negated_nav", None, processing_path="rule_based"),
        row("r_neg_4", "real_negation", "Đừng đổi sang cổng B2", "negated_replace", None, processing_path="rule_based"),
        row("r_neg_5", "real_negation", "Không đổi sang cổng B3", "negated_replace", None, processing_path="rule_based"),
        row("r_neg_6", "real_negation", "Đừng hủy chuyến", "negated_cancel", None, processing_path="rule_based"),
        row("r_neg_7", "real_negation", "Đừng tiếp tục", "negated_resume", None, processing_path="rule_based"),
        row("r_neg_8", "real_negation", "Không dừng lại", "negated_pause", None, processing_path="rule_based"),
        row("r_neg_9", "real_negation", "Chớ dẫn tôi đến cổng B1", "negated_nav", None, processing_path="rule_based"),
        row("r_neg_10", "real_negation", "Dẫn tôi đến cổng B1 hoặc B2", "ambiguous_target", None, processing_path="rule_based"),
        # Thông tin offline (6 câu)
        row("r_i_1", "real_info", "Xin chào robot", "greeting", None),
        row("r_i_2", "real_info", "Cảm ơn bạn nhiều", "thanks", None),
        row("r_i_3", "real_info", "Tạm biệt bạn", "goodbye", None),
        row("r_i_4", "real_info", "Wifi sân bay tên gì", "ask_wifi", None),
        row("r_i_5", "real_info", "Sạc điện thoại ở đâu", "ask_charging", None),
        row("r_i_6", "real_info", "Bây giờ là mấy giờ rồi", "ask_time", None),
        # Điểm không tồn tại trên bản đồ thật 22_10_c7 & thiếu đích (8 câu)
        row("r_nf_1", "real_not_found", "Dẫn tôi đến cổng A3", "place_not_found", None, note="A3 chỉ có ở mô phỏng, không có trên 22_10_c7"),
        row("r_nf_2", "real_not_found", "Đổi sang cổng A4", "place_not_found", None, note="A4 không có trên 22_10_c7"),
        row("r_nf_3", "real_not_found", "Dẫn tôi đến cổng A99", "place_not_found", None),
        row("r_nf_4", "real_not_found", "Cổng số 15 ở đâu", "place_not_found", None, note="gate_15 không có trên 22_10_c7"),
        row("r_nf_5", "real_not_found", "Khu ăn uống ở đâu", "place_not_found", None, note="food_court không có trên 22_10_c7"),
        row("r_nf_6", "real_not_found", "Cây ATM ở đâu", "place_not_found", None, note="atm không có trên 22_10_c7"),
        row("r_nf_7", "real_not_found", "Dẫn tôi đến", "missing_destination", None),
        row("r_nf_8", "real_not_found", "Đổi sang", "missing_destination", None),
        # Ngoài phạm vi / dễ nhận nhầm trên 22_10_c7 (16 câu)
        row("r_oos_1", "real_oos", "Huy hiệu này đẹp thật đấy", "unknown", None),
        row("r_oos_2", "real_oos", "Kể cho tôi một câu chuyện cười đi", "unknown", None),
        row("r_oos_3", "real_oos", "Khách sạn nào gần đây giá rẻ", "unknown", None),
        row("r_oos_4", "real_oos", "Chính sách hoàn vé máy bay thế nào", "unknown", None),
        row("r_oos_5", "real_oos", "Hôm nay thời tiết thế nào", "unknown", None),
        row("r_oos_6", "real_oos", "Chuyến bay VN215 có bị trễ không", "unknown", None),
        row("r_oos_7", "real_oos", "Đặt giúp tôi một chiếc taxi", "unknown", None),
        row("r_oos_8", "real_oos", "Giá vé đi Đà Nẵng bao nhiêu", "unknown", None),
        row("r_oos_9", "real_oos", "Chứng khoán hôm nay tăng hay giảm", "unknown", None),
        row("r_oos_10", "real_oos", "Thủ đô của nước Pháp là gì", "unknown", None),
        row("r_oos_11", "real_oos", "Bạn có người yêu chưa", "unknown", None),
        row("r_oos_12", "real_oos", "Bệnh viện gần đây cách bao xa", "unknown", None),
        row("r_oos_13", "real_oos", "Hộ chiếu hết hạn có bay được không", "unknown", None),
        row("r_oos_14", "real_oos", "Có khu vui chơi cho trẻ em không", "unknown", None),
        row("r_oos_15", "real_oos", "Quay phim ở sảnh được không", "unknown", None),
        row("r_oos_16", "real_oos", "Abcxyz lảm nhảm thử nghiệm", "unknown", None),
    ]
    assert len(items) == 80, f"Expected 80 real items, got {len(items)}"
    for idx, it in enumerate(items, 1):
        it['id'] = f"R{idx:02d}"
        it['split'] = 'real_22_10_c7'
    return items


def validate_and_split_main(items):
    with open(INTENTS_PATH, 'r', encoding='utf-8') as f:
        intents_cfg = json.load(f)
    with open(PLACES_SIM_PATH, 'r', encoding='utf-8') as f:
        places_cfg = json.load(f)

    valid_intents = {it['name'] for it in intents_cfg['intents']} | {
        'unknown', 'negated_nav', 'negated_pause', 'negated_resume',
        'negated_replace', 'negated_cancel', 'ambiguous_target',
        'missing_destination', 'place_not_found',
    }
    valid_places = set(places_cfg['places'].keys())
    valid_cats = set(places_cfg['categories'].keys()) | {
        p.get('category') for p in places_cfg['places'].values() if p.get('category')
    }

    seen = set()
    covered_23 = set()
    for it in items:
        k = ' '.join(it['text'].strip().lower().split())
        assert k not in seen, f"Duplicate: {it['text']!r}"
        seen.add(k)
        assert it['expected_intent'] in valid_intents, f"Bad intent: {it['expected_intent']}"
        if it['expected_target'] is not None:
            assert it['expected_target'] in valid_places, f"Bad target: {it['expected_target']}"
        if it['expected_category'] is not None:
            assert it['expected_category'] in valid_cats, f"Bad cat: {it['expected_category']}"
        if it['expected_intent'] in {x['name'] for x in intents_cfg['intents']}:
            covered_23.add(it['expected_intent'])

    assert covered_23 == {x['name'] for x in intents_cfg['intents']}, "Not all 23 intents covered!"

    # Stratified group-aware split: 250 dev / 110 test (exact 110 test across buckets)
    test_quota = {
        'info_social': 7,
        'location_query': 17,
        'guide_request': 6,
        'mission_control': 10,
        'info_query': 7,
        'edge_mission': 12,
        'negation_rule': 9,
        'confusing_oos': 12,
        'out_of_scope': 30,
    }
    assert sum(test_quota.values()) == 110

    rng = random.Random(SEED)
    by_b = defaultdict(lambda: defaultdict(list))
    for it in items:
        by_b[it['bucket']][it['group_id']].append(it)

    dev_g, test_g = set(), set()
    for b, gmap in sorted(by_b.items()):
        gids = sorted(gmap.keys())
        rng.shuffle(gids)
        t_cnt = 0
        for g in gids:
            sz = len(gmap[g])
            if t_cnt + sz <= test_quota[b]:
                for r in gmap[g]:
                    r['split'] = 'test'
                test_g.add(g)
                t_cnt += sz
            else:
                for r in gmap[g]:
                    r['split'] = 'dev'
                dev_g.add(g)
        assert t_cnt == test_quota[b], f"Bucket {b}: {t_cnt} != {test_quota[b]}"

    assert len(dev_g & test_g) == 0
    for idx, it in enumerate(items, 1):
        it['id'] = f"V{idx:03d}"

    dev_n = sum(1 for it in items if it['split'] == 'dev')
    test_n = sum(1 for it in items if it['split'] == 'test')
    assert dev_n == 254 and test_n == 110

    return {
        "metadata": {
            "version": "1.0",
            "seed": SEED,
            "catalog": "places_sim.json",
            "purpose": "Voice-realistic 23-intent scoring/threshold/priority survey (no SequenceMatcher)",
            "total": len(items),
            "dev_count": dev_n,
            "test_count": test_n,
            "bucket_counts": dict(Counter(it['bucket'] for it in items)),
            "split_bucket_counts": {
                sp: dict(Counter(it['bucket'] for it in items if it['split'] == sp))
                for sp in ("dev", "test")
            },
            "processing_path_counts": {
                sp: dict(Counter(it['processing_path'] for it in items if it['split'] == sp))
                for sp in ("dev", "test")
            },
            "ambiguous_label_count": sum(1 for it in items if it['ambiguous_label']),
        },
        "items": items,
    }


def main():
    main_items = build_23intent_items()
    main_ds = validate_and_split_main(main_items)
    out_main = os.path.join(SCRIPT_DIR, 'dataset_voice_23intents.json')
    with open(out_main, 'w', encoding='utf-8') as f:
        json.dump(main_ds, f, ensure_ascii=False, indent=2)

    real_items = build_real_22_10_c7_items()
    with open(PLACES_REAL_PATH, 'r', encoding='utf-8') as f:
        real_places = set(json.load(f)['places'].keys())
    seen_r = set()
    for it in real_items:
        k = ' '.join(it['text'].strip().lower().split())
        assert k not in seen_r, f"Duplicate real item: {it['text']!r}"
        seen_r.add(k)
        if it['expected_target'] is not None:
            assert it['expected_target'] in real_places, f"Target not in real places.json: {it['expected_target']}"

    real_ds = {
        "metadata": {
            "version": "1.0",
            "catalog": "places.json (22_10_c7)",
            "purpose": "Offline voice NLU validation on real robot map 22_10_c7 (NOT real robot hardware run)",
            "total": len(real_items),
            "bucket_counts": dict(Counter(it['bucket'] for it in real_items)),
            "processing_path_counts": dict(Counter(it['processing_path'] for it in real_items)),
        },
        "items": real_items,
    }
    out_real = os.path.join(SCRIPT_DIR, 'dataset_real_22_10_c7.json')
    with open(out_real, 'w', encoding='utf-8') as f:
        json.dump(real_ds, f, ensure_ascii=False, indent=2)

    print("Generated:", out_main)
    print(json.dumps(main_ds['metadata'], ensure_ascii=False, indent=2))
    print("Generated:", out_real)
    print(json.dumps(real_ds['metadata'], ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
