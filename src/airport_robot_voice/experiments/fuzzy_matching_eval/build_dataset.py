#!/usr/bin/env python3
"""
build_dataset.py — Xây dựng và kiểm chứng bộ dữ liệu độc lập 400 câu tiếng Việt
để đánh giá cơ chế so khớp gần đúng difflib.SequenceMatcher trong NLU.

Nguyên tắc thiết kế:
- Nhãn kỳ vọng (expected_intent, acceptable_intents, expected_action, expected_target,
  expected_category) được gán hoàn toàn từ nghĩa câu và đặc tả nghiệp vụ, KHÔNG lấy kết quả
  chạy NLU hiện tại làm đáp án.
- Phân tách rõ processing_path ('scoring' vs 'rule_based') theo kiến trúc xử lý của NluEngine.
- Chia tập lựa chọn tham số (dev = 300 câu) và tập đánh giá cuối cùng (test = 100 câu)
  với seed cố định (SEED = 42), phân tầng theo nhóm (bucket) và bảo đảm KHÔNG có hai biến thể
  cùng group_id xuất hiện đồng thời ở cả hai tập.
"""

import json
import os
import random
from collections import Counter, defaultdict

SEED = 42
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, '..', '..'))
INTENTS_PATH = os.path.join(PKG_DIR, 'config', 'intents.json')
PLACES_SIM_PATH = os.path.join(PKG_DIR, 'config', 'places_sim.json')
OUT_DATASET_PATH = os.path.join(SCRIPT_DIR, 'dataset.json')


def item(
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


def build_raw_items():
    items = []

    # =========================================================================
    # 1. CLEAN_IN_DOMAIN (100 câu đúng chính tả, bao phủ đủ 23 ý định)
    # =========================================================================
    clean_items = [
        # 1. greeting (4)
        item("c_greet_1", "clean_in_domain", "Xin chào bạn robot", "greeting", None),
        item("c_greet_2", "clean_in_domain", "Chào buổi sáng nhé", "greeting", None),
        item("c_greet_3", "clean_in_domain", "Alo robot ơi", "greeting", None),
        item("c_greet_4", "clean_in_domain", "Hello chào buổi chiều", "greeting", None),
        # 2. thanks (4)
        item("c_thanks_1", "clean_in_domain", "Cảm ơn robot rất nhiều", "thanks", None),
        item("c_thanks_2", "clean_in_domain", "Cám ơn bạn nha", "thanks", None),
        item("c_thanks_3", "clean_in_domain", "Thank you bạn nhé", "thanks", None),
        item("c_thanks_4", "clean_in_domain", "Thanks robot nhiều lắm", "thanks", None),
        # 3. goodbye (4)
        item("c_bye_1", "clean_in_domain", "Tạm biệt bạn nhé", "goodbye", None),
        item("c_bye_2", "clean_in_domain", "Hẹn gặp lại robot", "goodbye", None),
        item("c_bye_3", "clean_in_domain", "Chào tạm biệt mình đi đây", "goodbye", None),
        item("c_bye_4", "clean_in_domain", "Bye đủ rồi nhé", "goodbye", None),
        # 4. capability (4)
        item("c_cap_1", "clean_in_domain", "Robot có thể làm được gì", "capability", "help"),
        item("c_cap_2", "clean_in_domain", "Hướng dẫn tôi cách sử dụng bạn", "capability", "help"),
        item("c_cap_3", "clean_in_domain", "Bạn hỗ trợ được những việc gì", "capability", "help"),
        item("c_cap_4", "clean_in_domain", "Tôi có thể hỏi robot những gì", "capability", "help"),
        # 5. ask_gate_location (6)
        item("c_gate_1", "clean_in_domain", "Cổng A1 ở đâu vậy bạn", "ask_gate_location", "navigate", "gate_a1", "gate",
             acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True,
             note="Câu hỏi vị trí cổng hợp lệ: cả ask_gate_location và guide_me đều phát lệnh navigate tới gate_a1"),
        item("c_gate_2", "clean_in_domain", "Cổng A2 nằm ở chỗ nào", "ask_gate_location", "navigate", "gate_a2", "gate",
             acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True,
             note="Cả ask_gate_location và guide_me đều hợp lệ cho navigate gate_a2"),
        item("c_gate_3", "clean_in_domain", "Cổng B2 chỗ nào vậy", "ask_gate_location", "navigate", "gate_b2", "gate"),
        item("c_gate_4", "clean_in_domain", "Cổng khởi hành số 15 ở đâu", "ask_gate_location", "navigate", "gate_15", "gate"),
        item("c_gate_5", "clean_in_domain", "Cổng boarding A4 ở chỗ nào", "ask_gate_location", "navigate", "gate_a4", "gate"),
        item("c_gate_6", "clean_in_domain", "Tìm cổng ra máy bay A3 giúp tôi", "ask_gate_location", "navigate", "gate_a3", "gate",
             acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True,
             note="Câu tìm cổng cụ thể hợp lệ ở cả ask_gate_location và guide_me"),
        # 6. ask_checkin (5)
        item("c_chk_1", "clean_in_domain", "Quầy làm thủ tục ở đâu ạ", "ask_checkin", "navigate", "checkin", "checkin"),
        item("c_chk_2", "clean_in_domain", "Khu vực check in chỗ nào vậy", "ask_checkin", "navigate", "checkin", "checkin"),
        item("c_chk_3", "clean_in_domain", "Tôi muốn nộp hành lý ký gửi ở đâu", "ask_checkin", "navigate", "checkin", "checkin",
             acceptable_intents=["ask_checkin", "ask_baggage"], ambiguous_label=True,
             note="Nộp hành lý ký gửi có từ giao giữa ask_checkin và ask_baggage"),
        item("c_chk_4", "clean_in_domain", "Quầy vé hàng không ở đâu", "ask_checkin", "navigate", "checkin", "checkin"),
        item("c_chk_5", "clean_in_domain", "Tôi cần làm thủ tục lên máy bay", "ask_checkin", "navigate", "checkin", "checkin"),
        # 7. ask_toilet (5)
        item("c_wc_1", "clean_in_domain", "Nhà vệ sinh ở đâu vậy", "ask_toilet", "navigate", None, "toilet"),
        item("c_wc_2", "clean_in_domain", "Cho tôi hỏi toilet chỗ nào", "ask_toilet", "navigate", None, "toilet"),
        item("c_wc_3", "clean_in_domain", "Restroom gần nhất ở đâu", "ask_toilet", "navigate", None, "toilet"),
        item("c_wc_4", "clean_in_domain", "Phòng vệ sinh nam ở đâu ạ", "ask_toilet", "navigate", None, "toilet"),
        item("c_wc_5", "clean_in_domain", "Tôi muốn đi wc gần đây", "ask_toilet", "navigate", None, "toilet"),
        # 8. ask_food (4)
        item("c_food_1", "clean_in_domain", "Khu ăn uống ở chỗ nào vậy", "ask_food", "navigate", "food_court", "food"),
        item("c_food_2", "clean_in_domain", "Tôi đói bụng quá muốn tìm đồ ăn", "ask_food", "navigate", "food_court", "food"),
        item("c_food_3", "clean_in_domain", "Quán cà phê ở đâu bạn ơi", "ask_food", "navigate", "food_court", "food"),
        item("c_food_4", "clean_in_domain", "Khu food court nằm ở đâu", "ask_food", "navigate", "food_court", "food"),
        # 9. ask_baggage (4)
        item("c_bag_1", "clean_in_domain", "Băng chuyền hành lý ở đâu", "ask_baggage", "navigate", "baggage", "baggage"),
        item("c_bag_2", "clean_in_domain", "Tôi cần nhận hành lý ở khu nào", "ask_baggage", "navigate", "baggage", "baggage"),
        item("c_bag_3", "clean_in_domain", "Khu vực baggage claim ở đâu", "ask_baggage", "navigate", "baggage", "baggage"),
        item("c_bag_4", "clean_in_domain", "Lấy vali ở chỗ nào bạn", "ask_baggage", "navigate", "baggage", "baggage"),
        # 10. ask_info_desk (4)
        item("c_info_1", "clean_in_domain", "Quầy thông tin ở đâu vậy ạ", "ask_info_desk", "navigate", "info_desk", "info"),
        item("c_info_2", "clean_in_domain", "Tôi cần gặp nhân viên sân bay", "ask_info_desk", "navigate", "info_desk", "info"),
        item("c_info_3", "clean_in_domain", "Quầy hỗ trợ nằm ở chỗ nào", "ask_info_desk", "navigate", "info_desk", "info"),
        item("c_info_4", "clean_in_domain", "Information desk ở đâu bạn", "ask_info_desk", "navigate", "info_desk", "info"),
        # 11. ask_atm (4)
        item("c_atm_1", "clean_in_domain", "Cây ATM gần đây ở đâu", "ask_atm", "navigate", "atm", "service"),
        item("c_atm_2", "clean_in_domain", "Tôi muốn rút tiền mặt ở đâu", "ask_atm", "navigate", "atm", "service"),
        item("c_atm_3", "clean_in_domain", "Quầy đổi ngoại tệ chỗ nào", "ask_atm", "navigate", "atm", "service"),
        item("c_atm_4", "clean_in_domain", "Chỗ nào đổi tiền đô la vậy", "ask_atm", "navigate", "atm", "service"),
        # 12. ask_security (4)
        item("c_sec_1", "clean_in_domain", "Cửa an ninh ở đâu vậy", "ask_security", "navigate", "security", "security"),
        item("c_sec_2", "clean_in_domain", "Khu vực soi chiếu an ninh chỗ nào", "ask_security", "navigate", "security", "security"),
        item("c_sec_3", "clean_in_domain", "Kiểm tra an ninh đi lối nào ạ", "ask_security", "navigate", "security", "security"),
        item("c_sec_4", "clean_in_domain", "Tôi cần qua cửa kiểm tra an ninh", "ask_security", "navigate", "security", "security"),
        # 13. guide_me (8)
        item("c_guide_1", "clean_in_domain", "Dẫn tôi đến cổng A3 nhé", "guide_me", "navigate", "gate_a3", "gate"),
        item("c_guide_2", "clean_in_domain", "Đưa tôi tới cổng bê một", "guide_me", "navigate", "gate_b1", "gate"),
        item("c_guide_3", "clean_in_domain", "Chỉ đường cho tôi tới cổng A4", "guide_me", "navigate", "gate_a4", "gate"),
        item("c_guide_4", "clean_in_domain", "Dẫn đường giúp tôi đến nhà vệ sinh sảnh A", "guide_me", "navigate", "toilet_1", "toilet"),
        item("c_guide_5", "clean_in_domain", "Đưa tôi đến nhà vệ sinh sảnh B", "guide_me", "navigate", "toilet_2", "toilet"),
        item("c_guide_6", "clean_in_domain", "Dẫn tôi đi quầy làm thủ tục", "guide_me", "navigate", "checkin", "checkin",
             acceptable_intents=["guide_me", "ask_checkin"], ambiguous_label=True,
             note="Cả guide_me và ask_checkin đều dẫn tới checkin"),
        item("c_guide_7", "clean_in_domain", "Làm ơn dẫn tôi tới cổng số mười lăm", "guide_me", "navigate", "gate_15", "gate"),
        item("c_guide_8", "clean_in_domain", "Đi cùng tôi tới băng chuyền hành lý", "guide_me", "navigate", "baggage", "baggage",
             acceptable_intents=["guide_me", "ask_baggage"], ambiguous_label=True,
             note="Cả guide_me và ask_baggage đều dẫn tới baggage"),
        # 14. pause_robot (4)
        item("c_pause_1", "clean_in_domain", "Robot dừng lại một chút", "pause_robot", "pause"),
        item("c_pause_2", "clean_in_domain", "Khoan đã chờ tôi chút", "pause_robot", "pause"),
        item("c_pause_3", "clean_in_domain", "Đứng lại đợi tôi với", "pause_robot", "pause"),
        item("c_pause_4", "clean_in_domain", "Tạm dừng lại nhé bạn", "pause_robot", "pause"),
        # 15. resume_robot (4)
        item("c_resume_1", "clean_in_domain", "Chúng ta đi tiếp thôi", "resume_robot", "resume"),
        item("c_resume_2", "clean_in_domain", "Robot tiếp tục đi nào", "resume_robot", "resume"),
        item("c_resume_3", "clean_in_domain", "Đi tiếp nhé bạn", "resume_robot", "resume"),
        item("c_resume_4", "clean_in_domain", "Tiếp tục hành trình đi", "resume_robot", "resume"),
        # 16. replace_target (5)
        item("c_rep_1", "clean_in_domain", "Đổi sang cổng B2 giúp tôi", "replace_target", "replace", "gate_b2", "gate"),
        item("c_rep_2", "clean_in_domain", "Đổi điểm đến sang cổng A4", "replace_target", "replace", "gate_a4", "gate"),
        item("c_rep_3", "clean_in_domain", "Chuyển sang quầy thông tin nhé", "replace_target", "replace", "info_desk", "info"),
        item("c_rep_4", "clean_in_domain", "Đổi lộ trình sang nhà vệ sinh", "replace_target", "replace", None, "toilet"),
        item("c_rep_5", "clean_in_domain", "Thay đổi điểm đến sang khu ăn uống", "replace_target", "replace", "food_court", "food"),
        # 17. cancel_robot (4)
        item("c_cancel_1", "clean_in_domain", "Hủy đi bạn ơi", "cancel_robot", "cancel"),
        item("c_cancel_2", "clean_in_domain", "Thôi khỏi cần nhé", "cancel_robot", "cancel"),
        item("c_cancel_3", "clean_in_domain", "Hủy giúp tôi ngay", "cancel_robot", "cancel"),
        item("c_cancel_4", "clean_in_domain", "Hủy luôn đi robot", "cancel_robot", "cancel"),
        # 18. go_home (4)
        item("c_home_1", "clean_in_domain", "Robot quay về trạm sạc đi", "go_home", "navigate", "home", "charging"),
        item("c_home_2", "clean_in_domain", "Về chỗ cũ của bạn đi", "go_home", "navigate", "home", "charging"),
        item("c_home_3", "clean_in_domain", "Quay về vị trí sạc giúp tôi", "go_home", "navigate", "home", "charging"),
        item("c_home_4", "clean_in_domain", "Bạn về trạm nghỉ đi", "go_home", "navigate", "home", "charging"),
        # 19. ask_status (4)
        item("c_stat_1", "clean_in_domain", "Còn bao xa nữa thì tới", "ask_status", "status"),
        item("c_stat_2", "clean_in_domain", "Chúng ta sắp tới chưa bạn", "ask_status", "status"),
        item("c_stat_3", "clean_in_domain", "Kiểm tra trạng thái chuyến đi", "ask_status", "status"),
        item("c_stat_4", "clean_in_domain", "Bạn đang dẫn tôi đi đâu thế", "ask_status", "status"),
        # 20. ask_wifi (4)
        item("c_wifi_1", "clean_in_domain", "Tên wifi sân bay là gì", "ask_wifi", None),
        item("c_wifi_2", "clean_in_domain", "Làm sao kết nối wifi miễn phí", "ask_wifi", None),
        item("c_wifi_3", "clean_in_domain", "Mật khẩu wifi là gì vậy", "ask_wifi", None),
        item("c_wifi_4", "clean_in_domain", "Ở đây có wifi miễn phí không", "ask_wifi", None),
        # 21. ask_charging (4)
        item("c_chg_1", "clean_in_domain", "Chỗ sạc điện thoại ở đâu vậy", "ask_charging", None),
        item("c_chg_2", "clean_in_domain", "Tôi cần tìm ổ cắm điện sạc pin", "ask_charging", None),
        item("c_chg_3", "clean_in_domain", "Ở đây có chỗ sạc pin không", "ask_charging", None),
        item("c_chg_4", "clean_in_domain", "Tìm điểm sạc điện thoại giúp tôi", "ask_charging", None),
        # 22. ask_hours (4)
        item("c_hrs_1", "clean_in_domain", "Sân bay mở cửa mấy giờ vậy", "ask_hours", None),
        item("c_hrs_2", "clean_in_domain", "Giờ mở cửa dịch vụ là khi nào", "ask_hours", None),
        item("c_hrs_3", "clean_in_domain", "Nhà ga có đóng cửa buổi tối không", "ask_hours", None),
        item("c_hrs_4", "clean_in_domain", "Khi nào dịch vụ mở cửa lại", "ask_hours", None),
        # 23. ask_time (3)
        item("c_time_1", "clean_in_domain", "Bây giờ là mấy giờ rồi bạn", "ask_time", None),
        item("c_time_2", "clean_in_domain", "Cho tôi xem giờ hiện tại", "ask_time", None),
        item("c_time_3", "clean_in_domain", "Hiện tại mấy giờ rồi ạ", "ask_time", None),
    ]
    assert len(clean_items) == 100, f"clean_in_domain len={len(clean_items)}"
    items.extend(clean_items)

    # =========================================================================
    # 2. MISSING_CHAR (50 câu thiếu 1 ký tự — gồm cả từ dài >=5 và từ ngắn 3-4)
    #    Dùng group_id riêng biệt, không trùng với clean_in_domain!
    # =========================================================================
    missing_items = [
        # Từ dài len >= 5 bị mất 1 ký tự (không có boost khớp sẵn để đo thực _in_vocab)
        item("m_01", "missing_char", "Toiet ở chỗ nào", "ask_toilet", "navigate", None, "toilet"),
        item("m_02", "missing_char", "Restrom ở chỗ nào", "ask_toilet", "navigate", None, "toilet"),
        item("m_03", "missing_char", "Khu bagage ở chỗ nào", "ask_baggage", "navigate", "baggage", "baggage"),
        item("m_04", "missing_char", "Cổng bording A2", "ask_gate_location", "navigate", "gate_a2", "gate",
             acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        item("m_05", "missing_char", "Quầy informaton ở đâu", "ask_info_desk", "navigate", "info_desk", "info"),
        item("m_06", "missing_char", "Khu food cout ở đâu", "ask_food", "navigate", "food_court", "food"),
        item("m_07", "missing_char", "Baggage clai ở đâu", "ask_baggage", "navigate", "baggage", "baggage"),
        item("m_08", "missing_char", "Chek in ở đâu", "ask_checkin", "navigate", "checkin", "checkin"),
        item("m_09", "missing_char", "Helo bạn", "greeting", None),
        item("m_10", "missing_char", "Thnks bạn nhé", "thanks", None),
        item("m_11", "missing_char", "Chào robo", "greeting", None),
        item("m_12", "missing_char", "Khoa đã chút", "pause_robot", "pause"),
        item("m_13", "missing_char", "Phòn vệ sinh ở đâu", "ask_toilet", "navigate", None, "toilet"),
        item("m_14", "missing_char", "Sạc điện thoạ ở đâu", "ask_charging", None),
        item("m_15", "missing_char", "Quầy thôn tin ở đâu", "ask_info_desk", "navigate", "info_desk", "info"),
        item("m_16", "missing_char", "Đổi ngoại tệ ở đâu", "ask_atm", "navigate", "atm", "service"),
        item("m_17", "missing_char", "Đổi ngoạ tệ ở đâu", "ask_atm", "navigate", "atm", "service"),
        item("m_18", "missing_char", "Trạn thái chuyến đi", "ask_status", "status"),
        item("m_19", "missing_char", "Đổi lộ trìn sang B1", "replace_target", "replace", "gate_b1", "gate"),
        item("m_20", "missing_char", "Đổi hươn sang cổng A4", "replace_target", "replace", "gate_a4", "gate"),
        item("m_21", "missing_char", "Hủy nhiê vụ ngay", "cancel_robot", "cancel"),
        item("m_22", "missing_char", "Hủy chuyê đi ngay", "cancel_robot", "cancel"),
        item("m_23", "missing_char", "Chỉ đươn tới A3", "guide_me", "navigate", "gate_a3", "gate"),
        item("m_24", "missing_char", "Chào buổi chiê", "greeting", None),
        item("m_25", "missing_char", "Có quán ăn nhan không", "ask_food", "navigate", "food_court", "food"),
        item("m_26", "missing_char", "Cảm ơn nhiê lắm", "thanks", None),
        item("m_27", "missing_char", "Chún ta đi tiếp", "resume_robot", "resume"),
        item("m_28", "missing_char", "Baggag claim chỗ nào", "ask_baggage", "navigate", "baggage", "baggage"),
        item("m_29", "missing_char", "Restroo gần nhất", "ask_toilet", "navigate", None, "toilet"),
        item("m_30", "missing_char", "Informatio ở chỗ nào", "ask_info_desk", "navigate", "info_desk", "info"),
        item("m_31", "missing_char", "Toilt gần đây", "ask_toilet", "navigate", None, "toilet"),
        item("m_32", "missing_char", "Boardin cổng A1", "ask_gate_location", "navigate", "gate_a1", "gate",
             acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        # Từ ngắn hơn (len 3-4) bị mất 1 ký tự
        item("m_33", "missing_char", "Wif miễn phí ở đâu", "ask_wifi", None),
        item("m_34", "missing_char", "Cổn A2 ở chỗ nào", "ask_gate_location", "navigate", "gate_a2", "gate",
             acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        item("m_35", "missing_char", "Quầ thông tin ở đâu", "ask_info_desk", "navigate", "info_desk", "info"),
        item("m_36", "missing_char", "Dừn lại chút", "pause_robot", "pause"),
        item("m_37", "missing_char", "Tiế tục đi nào", "resume_robot", "resume"),
        item("m_38", "missing_char", "Cửa an nin ở đâu", "ask_security", "navigate", "security", "security"),
        item("m_39", "missing_char", "Băng chuyền hàn lý", "ask_baggage", "navigate", "baggage", "baggage"),
        item("m_40", "missing_char", "Quay về trạ sạc", "go_home", "navigate", "home", "charging"),
        item("m_41", "missing_char", "Cây at ở đâu", "ask_atm", "navigate", "atm", "service"),
        item("m_42", "missing_char", "Rút tiề mặt ở đâu", "ask_atm", "navigate", "atm", "service"),
        item("m_43", "missing_char", "Khu ăn uốn ở đâu", "ask_food", "navigate", "food_court", "food"),
        item("m_44", "missing_char", "Tôi khát nươ quá", "ask_food", "navigate", "food_court", "food"),
        item("m_45", "missing_char", "Lấy val ở chỗ nào", "ask_baggage", "navigate", "baggage", "baggage"),
        item("m_46", "missing_char", "Sạc pi điện thoại", "ask_charging", None),
        item("m_47", "missing_char", "Sân bay mở cư mấy giờ", "ask_hours", None),
        item("m_48", "missing_char", "Hiện tại mấ giờ rồi", "ask_time", None),
        item("m_49", "missing_char", "Tạm biệ bạn nhé", "goodbye", None),
        item("m_50", "missing_char", "Cach sử dụng bạn", "capability", "help"),
    ]
    # Note: fix m_16 to actually drop a char! ('ngoại' -> 'ngại' instead of typo-free)
    missing_items[15] = item("m_16", "missing_char", "Hươn dẫn sử dụng", "capability", "help")
    # Fix m_50 to actually drop a char ('cách' -> 'các')
    missing_items[49] = item("m_50", "missing_char", "Cách s dụng bạn", "capability", "help")
    assert len(missing_items) == 50, f"missing_char len={len(missing_items)}"
    items.extend(missing_items)

    # =========================================================================
    # 3. EXTRA_CHAR (50 câu thừa 1 ký tự — gồm cả từ dài >=5 và từ ngắn 3-4)
    # =========================================================================
    extra_items = [
        item("e_01", "extra_char", "Toilett ở chỗ nào", "ask_toilet", "navigate", None, "toilet"),
        item("e_02", "extra_char", "Restroomm ở đâu", "ask_toilet", "navigate", None, "toilet"),
        item("e_03", "extra_char", "Khu baggagee ở đâu", "ask_baggage", "navigate", "baggage", "baggage"),
        item("e_04", "extra_char", "Cổng boardingg A1", "ask_gate_location", "navigate", "gate_a1", "gate",
             acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        item("e_05", "extra_char", "Quầy informationn ở đâu", "ask_info_desk", "navigate", "info_desk", "info"),
        item("e_06", "extra_char", "Khu food courtt ở đâu", "ask_food", "navigate", "food_court", "food"),
        item("e_07", "extra_char", "Baggage claimm chỗ nào", "ask_baggage", "navigate", "baggage", "baggage"),
        item("e_08", "extra_char", "Checkk in chỗ nào", "ask_checkin", "navigate", "checkin", "checkin"),
        item("e_09", "extra_char", "Helloo bạn ơi", "greeting", None),
        item("e_10", "extra_char", "Thankss bạn nhé", "thanks", None),
        item("e_11", "extra_char", "Robott ơi giúp mình", "greeting", None),
        item("e_12", "extra_char", "Khoann chút đã", "pause_robot", "pause"),
        item("e_13", "extra_char", "Phòngg vệ sinh đâu", "ask_toilet", "navigate", None, "toilet"),
        item("e_14", "extra_char", "Chỗ sạc điện thoạii", "ask_charging", None),
        item("e_15", "extra_char", "Quầy thôngg tin đâu", "ask_info_desk", "navigate", "info_desk", "info"),
        item("e_16", "extra_char", "Hươngg dẫn cách dùng", "capability", "help"),
        item("e_17", "extra_char", "Đổi ngoạii tệ đâu", "ask_atm", "navigate", "atm", "service"),
        item("e_18", "extra_char", "Trạngg thái đi", "ask_status", "status"),
        item("e_19", "extra_char", "Đổi lộ trìnhh sang A4", "replace_target", "replace", "gate_a4", "gate"),
        item("e_20", "extra_char", "Đổi hướngg sang B2", "replace_target", "replace", "gate_b2", "gate"),
        item("e_21", "extra_char", "Hủy nhiệmm vụ", "cancel_robot", "cancel"),
        item("e_22", "extra_char", "Hủy chuyếnn đi", "cancel_robot", "cancel"),
        item("e_23", "extra_char", "Chỉ đườngg tới A2", "guide_me", "navigate", "gate_a2", "gate"),
        item("e_24", "extra_char", "Chào buổi chiềuu", "greeting", None),
        item("e_25", "extra_char", "Quán ăn nhanhh ở đâu", "ask_food", "navigate", "food_court", "food"),
        item("e_26", "extra_char", "Cảm ơn nhiềuu nhé", "thanks", None),
        item("e_27", "extra_char", "Chúngg ta đi tiếp", "resume_robot", "resume"),
        item("e_28", "extra_char", "Thankk you nhé", "thanks", None),
        item("e_29", "extra_char", "Restrooom gần nhất", "ask_toilet", "navigate", None, "toilet"),
        item("e_30", "extra_char", "Informatioon desk đâu", "ask_info_desk", "navigate", "info_desk", "info"),
        item("e_31", "extra_char", "Toilket gần đây", "ask_toilet", "navigate", None, "toilet"),
        item("e_32", "extra_char", "Boardinng cổng B1", "ask_gate_location", "navigate", "gate_b1", "gate",
             acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        # Từ ngắn hơn (len 3-4) bị thừa 1 ký tự
        item("e_33", "extra_char", "Wifii ở đâu vậy", "ask_wifi", None),
        item("e_34", "extra_char", "Cổngg A4 chỗ nào", "ask_gate_location", "navigate", "gate_a4", "gate",
             acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        item("e_35", "extra_char", "Quầyy thông tin đâu", "ask_info_desk", "navigate", "info_desk", "info"),
        item("e_36", "extra_char", "Dừngg lại chút", "pause_robot", "pause"),
        item("e_37", "extra_char", "Tiếpp tục đi", "resume_robot", "resume"),
        item("e_38", "extra_char", "Cửa an ninhh ở đâu", "ask_security", "navigate", "security", "security"),
        item("e_39", "extra_char", "Băng chuyền hànhh lý", "ask_baggage", "navigate", "baggage", "baggage"),
        item("e_40", "extra_char", "Quay về trạmm sạc", "go_home", "navigate", "home", "charging"),
        item("e_41", "extra_char", "Cây atmm chỗ nào", "ask_atm", "navigate", "atm", "service"),
        item("e_42", "extra_char", "Rút tiềnn mặt đâu", "ask_atm", "navigate", "atm", "service"),
        item("e_43", "extra_char", "Khu ăn uốngg ở đâu", "ask_food", "navigate", "food_court", "food"),
        item("e_44", "extra_char", "Khát nướcc quá", "ask_food", "navigate", "food_court", "food"),
        item("e_45", "extra_char", "Lấy valii ở đâu", "ask_baggage", "navigate", "baggage", "baggage"),
        item("e_46", "extra_char", "Sạcc pin ở đâu", "ask_charging", None),
        item("e_47", "extra_char", "Mở cửaa mấy giờ", "ask_hours", None),
        item("e_48", "extra_char", "Bây giờờ mấy giờ", "ask_time", None),
        item("e_49", "extra_char", "Tạm biệtt nhé", "goodbye", None),
        item("e_50", "extra_char", "Chàoo bạn nhé", "greeting", None),
    ]
    assert len(extra_items) == 50, f"extra_char len={len(extra_items)}"
    items.extend(extra_items)

    # =========================================================================
    # 4. WRONG_CHAR (50 câu sai 1 ký tự / đảo ký tự — gồm cả len >=5 và len 3-4)
    # =========================================================================
    wrong_items = [
        item("w_01", "wrong_char", "Toilat ở đâu vậy", "ask_toilet", "navigate", None, "toilet"),
        item("w_02", "wrong_char", "Restroam gần nhất", "ask_toilet", "navigate", None, "toilet"),
        item("w_03", "wrong_char", "Khu baggege ở đâu", "ask_baggage", "navigate", "baggage", "baggage"),
        item("w_04", "wrong_char", "Cổng boardimg A1", "ask_gate_location", "navigate", "gate_a1", "gate",
             acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        item("w_05", "wrong_char", "Quầy informasion đâu", "ask_info_desk", "navigate", "info_desk", "info"),
        item("w_06", "wrong_char", "Khu food coart ở đâu", "ask_food", "navigate", "food_court", "food"),
        item("w_07", "wrong_char", "Baggage cliam chỗ nào", "ask_baggage", "navigate", "baggage", "baggage"),
        item("w_08", "wrong_char", "Cheak in chỗ nào", "ask_checkin", "navigate", "checkin", "checkin"),
        item("w_09", "wrong_char", "Hella bạn ơi", "greeting", None),
        item("w_10", "wrong_char", "Thanka bạn nhé", "thanks", None),
        item("w_11", "wrong_char", "Chào robox", "greeting", None),
        item("w_12", "wrong_char", "Khoam đã bạn", "pause_robot", "pause"),
        item("w_13", "wrong_char", "Phòmg vệ sinh đâu", "ask_toilet", "navigate", None, "toilet"),
        item("w_14", "wrong_char", "Sạc điện thoạu đâu", "ask_charging", None),
        item("w_15", "wrong_char", "Quầy thômg tin đâu", "ask_info_desk", "navigate", "info_desk", "info"),
        item("w_16", "wrong_char", "Hươmg dẫn sử dụng", "capability", "help"),
        item("w_17", "wrong_char", "Đổi ngoạu tệ ở đâu", "ask_atm", "navigate", "atm", "service"),
        item("w_18", "wrong_char", "Trạmg thái chuyến đi", "ask_status", "status"),
        item("w_19", "wrong_char", "Đổi lộ trìmh sang B1", "replace_target", "replace", "gate_b1", "gate"),
        item("w_20", "wrong_char", "Đổi hươmg sang A4", "replace_target", "replace", "gate_a4", "gate"),
        item("w_21", "wrong_char", "Hủy nhiệk vụ đi", "cancel_robot", "cancel"),
        item("w_22", "wrong_char", "Hủy chuyếm đi", "cancel_robot", "cancel"),
        item("w_23", "wrong_char", "Chỉ đươmg tới A3", "guide_me", "navigate", "gate_a3", "gate"),
        item("w_24", "wrong_char", "Chào buổi chiềk", "greeting", None),
        item("w_25", "wrong_char", "Quán ăn nhamh đâu", "ask_food", "navigate", "food_court", "food"),
        item("w_26", "wrong_char", "Cảm ơn nhiềk lắm", "thanks", None),
        item("w_27", "wrong_char", "Chúmg ta đi tiếp", "resume_robot", "resume"),
        item("w_28", "wrong_char", "Toielt ở chỗ nào", "ask_toilet", "navigate", None, "toilet"),
        item("w_29", "wrong_char", "Restrrom ở đâu", "ask_toilet", "navigate", None, "toilet"),
        item("w_30", "wrong_char", "Informstion ở đâu", "ask_info_desk", "navigate", "info_desk", "info"),
        item("w_31", "wrong_char", "Robit ơi giúp tôi", "greeting", None),
        item("w_32", "wrong_char", "Boardong cổng B2", "ask_gate_location", "navigate", "gate_b2", "gate",
             acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        # Từ ngắn hơn (len 3-4) bị sai 1 ký tự
        item("w_33", "wrong_char", "Wifu miễn phí đâu", "ask_wifi", None),
        item("w_34", "wrong_char", "Cổmg A3 ở đâu", "ask_gate_location", "navigate", "gate_a3", "gate",
             acceptable_intents=["ask_gate_location", "guide_me"], ambiguous_label=True),
        item("w_35", "wrong_char", "Quằy thông tin đâu", "ask_info_desk", "navigate", "info_desk", "info"),
        item("w_36", "wrong_char", "Dừmg lại chút", "pause_robot", "pause"),
        item("w_37", "wrong_char", "Tiếq tục đi nào", "resume_robot", "resume"),
        item("w_38", "wrong_char", "Cửa an nimh ở đâu", "ask_security", "navigate", "security", "security"),
        item("w_39", "wrong_char", "Băng chuyền hàmh lý", "ask_baggage", "navigate", "baggage", "baggage"),
        item("w_40", "wrong_char", "Quay về trạn sạc", "go_home", "navigate", "home", "charging"),
        item("w_41", "wrong_char", "Cây atn ở đâu", "ask_atm", "navigate", "atm", "service"),
        item("w_42", "wrong_char", "Rút tiềm mặt ở đâu", "ask_atm", "navigate", "atm", "service"),
        item("w_43", "wrong_char", "Khu ăn uốmg ở đâu", "ask_food", "navigate", "food_court", "food"),
        item("w_44", "wrong_char", "Khát nươk quá", "ask_food", "navigate", "food_court", "food"),
        item("w_45", "wrong_char", "Lấy vala ở chỗ nào", "ask_baggage", "navigate", "baggage", "baggage"),
        item("w_46", "wrong_char", "Sạt pin ở đâu", "ask_charging", None),
        item("w_47", "wrong_char", "Mở cưa mấy giơ", "ask_hours", None),
        item("w_48", "wrong_char", "Hiện tại mấk giờ", "ask_time", None),
        item("w_49", "wrong_char", "Tạm biệk nhé", "goodbye", None),
        item("w_50", "wrong_char", "Chàp bạn nhé", "greeting", None),
    ]
    # Note: w_47 'cưa'/'giơ' already match after clean(), replace with true wrong char 'cửk'
    wrong_items[46] = item("w_47", "wrong_char", "Mở cửk mấy giờ", "ask_hours", None)
    assert len(wrong_items) == 50, f"wrong_char len={len(wrong_items)}"
    items.extend(wrong_items)

    # =========================================================================
    # 5. NEAR_HOMOGRAPH (50 câu chứa từ gần giống từ vựng nhưng KHÁC NGHĨA -> unknown)
    #    Thiết kế khách quan bằng từ tiếng Việt/Anh thật cách 1-2 edit từ _vocab!
    # =========================================================================
    homograph_items = [
        # Gần với từ vựng len >= 5 (nguy cơ false match ngay cả ở min_len=5!)
        item("h_01", "near_homograph", "Khoang hành khách rộng không", "unknown", None, note="khoang ~ khoan (pause_robot)"),
        item("h_02", "near_homograph", "Khoanh vùng sự cố thế nào", "unknown", None, note="khoanh ~ khoan (pause_robot)"),
        item("h_03", "near_homograph", "Nghiêm túc quá vậy", "unknown", None, note="nghiêm ~ nhiêm (cancel_robot)"),
        item("h_04", "near_homograph", "Hạng thương gia bao nhiêu tiền", "unknown", None, note="thương ~ hương (replace_target)"),
        item("h_05", "near_homograph", "Phương án dự phòng là gì", "unknown", None, note="phương ~ hương (replace_target)"),
        item("h_06", "near_homograph", "Chương trình khuyến mãi hôm nay", "unknown", None, note="chương ~ hương + trinh (replace_target)"),
        item("h_07", "near_homograph", "Khuyên bảo nhân viên giúp tôi", "unknown", None, note="khuyên ~ chuyên (cancel_robot)"),
        item("h_08", "near_homograph", "Thuyên giảm triệu chứng rồi", "unknown", None, note="thuyên ~ chuyên (cancel_robot)"),
        item("h_09", "near_homograph", "Dương lịch hôm nay ngày mấy", "unknown", None, note="dương ~ đương (guide_me)"),
        item("h_10", "near_homograph", "Tương lai ngành hàng không", "unknown", None, note="tương ~ đương (guide_me)"),
        item("h_11", "near_homograph", "Lương tháng phi công cao không", "unknown", None, note="lương ~ đương (guide_me)"),
        item("h_12", "near_homograph", "Gương mặt tôi mệt quá", "unknown", None, note="gương ~ đương (guide_me)"),
        item("h_13", "near_homograph", "Trông trẻ ở đây có không", "unknown", None, note="trông ~ thông (ask_info_desk)"),
        item("h_14", "near_homograph", "Chống ồn tai nghe tốt không", "unknown", None, note="chông ~ thông (ask_info_desk)"),
        item("h_15", "near_homograph", "Tranh luận về giá vé", "unknown", None, note="tranh ~ trang (ask_status)"),
        item("h_16", "near_homograph", "Trong suốt hành trình ngủ ngon", "unknown", None, note="trong ~ trang (ask_status)"),
        item("h_17", "near_homograph", "Chinh phục đỉnh cao mới", "unknown", None, note="chinh ~ trinh (replace_target)"),
        item("h_18", "near_homograph", "Khiếu nại trễ chuyến ở đâu", "unknown", None, note="khiêu ~ chiêu (ask_security/greeting)"),
        item("h_19", "near_homograph", "Phiếu giảm giá dùng thế nào", "unknown", None, note="phiêu ~ chiêu"),
        item("h_20", "near_homograph", "Giá vé năm triệu đồng", "unknown", None, note="triêu ~ chiêu"),
        item("h_21", "near_homograph", "Thành phố này đẹp quá", "unknown", None, note="thanh ~ nhanh (ask_food)"),
        item("h_22", "near_homograph", "Trời lạnh quá bạn ơi", "unknown", None, note="lanh ~ nhanh (ask_food)"),
        item("h_23", "near_homograph", "Khiêm tốn là đức tính tốt", "unknown", None, note="khiêm ~ nhiêm (cancel_robot)"),
        item("h_24", "near_homograph", "Chiêm ngưỡng cảnh hoàng hôn", "unknown", None, note="chiêm ~ nhiêm (cancel_robot)"),
        item("h_25", "near_homograph", "Niềm vui du lịch thật tuyệt", "unknown", None, note="niêm ~ nhiêm (cancel_robot)"),
        item("h_26", "near_homograph", "Bé ngoan ngồi yên nhé", "unknown", None, note="ngoan ~ khoan (pause_robot)"),
        item("h_27", "near_homograph", "Count số người trong sảnh", "unknown", None, note="count ~ court (ask_food)"),
        item("h_28", "near_homograph", "Think kỹ trước khi mua vé", "unknown", None, note="think ~ thank (thanks)"),
        item("h_29", "near_homograph", "Boating mùa hè rất vui", "unknown", None, note="boating ~ boarding (ask_gate_location)"),
        item("h_30", "near_homograph", "Towel giấy có sẵn không", "unknown", None, note="towel ~ toilet (ask_toilet)"),
        # Gần với từ vựng len 3-4 (nguy cơ bùng phát khi hạ min_len xuống 3 hoặc 4!)
        item("h_31", "near_homograph", "Chồng tôi đang đợi ngoài sảnh", "unknown", None, note="chông ~ công (ask_gate_location/guide_me)"),
        item("h_32", "near_homograph", "Trưng bày ảnh nghệ thuật đẹp", "unknown", None, note="trưng ~ dưng (pause_robot)"),
        item("h_33", "near_homograph", "Chính sách hoàn vé thế nào", "unknown", None, note="chinh ~ ninh (ask_security)"),
        item("h_34", "near_homograph", "Thiệp mời hội nghị này đẹp", "unknown", None, note="thiêp ~ tiêp (resume_robot)"),
        item("h_35", "near_homograph", "Tinh thần thoải mái lắm", "unknown", None, note="tinh ~ trinh/ninh"),
        item("h_36", "near_homograph", "Dùng thẻ tín dụng được không", "unknown", None, note="dung ~ dưng (pause_robot)"),
        item("h_37", "near_homograph", "Rừng cây xanh ngoài cửa sổ", "unknown", None, note="rưng ~ dưng (pause_robot)"),
        item("h_38", "near_homograph", "Đau lưng vì ngồi máy bay lâu", "unknown", None, note="lưng ~ dưng (pause_robot)"),
        item("h_39", "near_homograph", "Xếp hàng chờ taxi ngoài kia", "unknown", None, note="xêp ~ tiêp (resume_robot)"),
        item("h_40", "near_homograph", "Chụp hình kỷ niệm ở sảnh", "unknown", None, note="hinh ~ ninh (ask_security)"),
        item("h_41", "near_homograph", "Kính mắt tôi bị mờ rồi", "unknown", None, note="kinh ~ ninh (ask_security)"),
        item("h_42", "near_homograph", "Sông Hồng hôm nay nước lớn", "unknown", None, note="sông/hông ~ công"),
        item("h_43", "near_homograph", "Trồng hoa trong sảnh rất đẹp", "unknown", None, note="trông ~ công/thông"),
        item("h_44", "near_homograph", "Trăm năm hạnh phúc nhé", "unknown", None, note="trăm ~ tram (go_home)"),
        item("h_45", "near_homograph", "Chạm nhẹ màn hình cảm ứng", "unknown", None, note="cham ~ tram (go_home)"),
        item("h_46", "near_homograph", "Quay phim phong cảnh ở đây", "unknown", None, note="quay ~ quây + phong"),
        item("h_47", "near_homograph", "Huy hiệu này đẹp thật đấy", "unknown", None, note="huy ~ cancel_robot (chứa từ đồng âm 'huy')"),
        item("h_48", "near_homograph", "Duy nhất một chuyến bay tối", "unknown", None, note="duy ~ huy (cancel_robot)"),
        item("h_49", "near_homograph", "Thủy tinh dễ vỡ cẩn thận", "unknown", None, note="thuy ~ huy (cancel_robot)"),
        item("h_50", "near_homograph", "Đúng giờ khởi hành chứ", "unknown", None, note="đung ~ đưng/dưng + giơ/khơi"),
    ]
    assert len(homograph_items) == 50, f"near_homograph len={len(homograph_items)}"
    items.extend(homograph_items)

    # =========================================================================
    # 6. NEGATION_AND_CONTROL (50 câu phủ định và điều khiển chuyến đi)
    #    Phân rõ processing_path='rule_based' (28 câu) vs 'scoring' (22 câu)
    # =========================================================================
    neg_ctrl_items = [
        # --- Rule-based: Phủ định 5 nhóm hành động (18 câu) ---
        item("nc_01", "negation_and_control", "Đừng dẫn tôi đến cổng A1", "negated_nav", None, processing_path="rule_based"),
        item("nc_02", "negation_and_control", "Không dẫn tôi đến cổng B2", "negated_nav", None, processing_path="rule_based"),
        item("nc_03", "negation_and_control", "Chớ dẫn tôi đến cổng A3", "negated_nav", None, processing_path="rule_based"),
        item("nc_04", "negation_and_control", "Không muốn đến cổng A3", "negated_nav", None, processing_path="rule_based"),
        item("nc_05", "negation_and_control", "Dừng dẫn tôi đến cổng A4", "negated_nav", None, processing_path="rule_based"),
        item("nc_06", "negation_and_control", "Đừng đưa tôi tới nhà vệ sinh", "negated_nav", None, processing_path="rule_based"),
        item("nc_07", "negation_and_control", "Đừng đổi sang cổng B2", "negated_replace", None, processing_path="rule_based"),
        item("nc_08", "negation_and_control", "Không đổi sang cổng A4", "negated_replace", None, processing_path="rule_based"),
        item("nc_09", "negation_and_control", "Đừng chuyển sang quầy thông tin", "negated_replace", None, processing_path="rule_based"),
        item("nc_10", "negation_and_control", "Thôi không đổi nữa", "negated_replace", None, processing_path="rule_based"),
        item("nc_11", "negation_and_control", "Đừng hủy chuyến", "negated_cancel", None, processing_path="rule_based"),
        item("nc_12", "negation_and_control", "Không hủy chuyến đi", "negated_cancel", None, processing_path="rule_based"),
        item("nc_13", "negation_and_control", "Không hủy nhiệm vụ nhé", "negated_cancel", None, processing_path="rule_based"),
        item("nc_14", "negation_and_control", "Đừng tiếp tục nữa", "negated_resume", None, processing_path="rule_based"),
        item("nc_15", "negation_and_control", "Không đi tiếp đâu", "negated_resume", None, processing_path="rule_based"),
        item("nc_16", "negation_and_control", "Không dừng lại nhé robot", "negated_pause", None, processing_path="rule_based"),
        item("nc_17", "negation_and_control", "Đừng dừng lại ở đây", "negated_pause", None, processing_path="rule_based"),
        item("nc_18", "negation_and_control", "Đừng tạm dừng bạn ơi", "negated_pause", None, processing_path="rule_based"),
        # --- Rule-based: Hủy hợp lệ qua quy tắc (6 câu) ---
        item("nc_19", "negation_and_control", "Không cần nữa bạn ơi", "cancel_robot", "cancel", processing_path="rule_based"),
        item("nc_20", "negation_and_control", "Không đi nữa nhé", "cancel_robot", "cancel", processing_path="rule_based"),
        item("nc_21", "negation_and_control", "Thôi không đi nữa đâu", "cancel_robot", "cancel", processing_path="rule_based"),
        item("nc_22", "negation_and_control", "Hủy chuyến đi giúp tôi", "cancel_robot", "cancel", processing_path="rule_based"),
        item("nc_23", "negation_and_control", "Hủy nhiệm vụ hiện tại", "cancel_robot", "cancel", processing_path="rule_based"),
        item("nc_24", "negation_and_control", "Không cần dẫn nữa đâu", "cancel_robot", "cancel", processing_path="rule_based"),
        # --- Rule-based: Đa đích (ambiguous_target) (4 câu) ---
        item("nc_25", "negation_and_control", "Dẫn tôi đến cổng A1 hay A2", "ambiguous_target", None, processing_path="rule_based"),
        item("nc_26", "negation_and_control", "Đi cổng B1 hoặc cổng B2", "ambiguous_target", None, processing_path="rule_based"),
        item("nc_27", "negation_and_control", "Đưa tôi đến quầy thông tin hay cây ATM", "ambiguous_target", None, processing_path="rule_based"),
        item("nc_28", "negation_and_control", "Đổi sang cổng A3 hoặc cổng A4", "ambiguous_target", None, processing_path="rule_based"),
        # --- Scoring-based: Điều khiển chuyến đi qua bước chấm điểm (22 câu) ---
        item("nc_29", "negation_and_control", "Dừng lại giúp tôi", "pause_robot", "pause", processing_path="scoring"),
        item("nc_30", "negation_and_control", "Chờ tôi một lát nhé", "pause_robot", "pause", processing_path="scoring"),
        item("nc_31", "negation_and_control", "Đợi một chút bạn ơi", "pause_robot", "pause", processing_path="scoring"),
        item("nc_32", "negation_and_control", "Khoan hẵng đi tiếp", "pause_robot", "pause", processing_path="scoring",
             acceptable_intents=["pause_robot", "resume_robot"], ambiguous_label=True,
             note="Câu chứa cả 'khoan hẵng' và 'đi tiếp'; nghĩa là pause"),
        item("nc_33", "negation_and_control", "Đi tiếp thôi nào", "resume_robot", "resume", processing_path="scoring"),
        item("nc_34", "negation_and_control", "Tiếp tục di chuyển nhé", "resume_robot", "resume", processing_path="scoring"),
        item("nc_35", "negation_and_control", "Robot đi tiếp đi", "resume_robot", "resume", processing_path="scoring"),
        item("nc_36", "negation_and_control", "Hủy giúp mình", "cancel_robot", "cancel", processing_path="scoring"),
        item("nc_37", "negation_and_control", "Thôi khỏi cần nhé bạn", "cancel_robot", "cancel", processing_path="scoring"),
        item("nc_38", "negation_and_control", "Đổi đích sang cổng A2", "replace_target", "replace", "gate_a2", "gate", processing_path="scoring"),
        item("nc_39", "negation_and_control", "Chuyển sang cổng B1", "replace_target", "replace", "gate_b1", "gate", processing_path="scoring"),
        item("nc_40", "negation_and_control", "Đổi sang quầy làm thủ tục", "replace_target", "replace", "checkin", "checkin", processing_path="scoring"),
        item("nc_41", "negation_and_control", "Đổi sang cửa an ninh", "replace_target", "replace", "security", "security", processing_path="scoring"),
        item("nc_42", "negation_and_control", "Đổi sang cây ATM", "replace_target", "replace", "atm", "service", processing_path="scoring"),
        item("nc_43", "negation_and_control", "Đổi sang cổng A99", "place_not_found", None, processing_path="scoring"),
        item("nc_44", "negation_and_control", "Đổi điểm đến", "missing_destination", None, processing_path="scoring"),
        item("nc_45", "negation_and_control", "Dẫn tôi đến cổng C9", "place_not_found", None, processing_path="scoring"),
        item("nc_46", "negation_and_control", "Dẫn tôi đến cổng A123", "place_not_found", None, processing_path="scoring"),
        item("nc_47", "negation_and_control", "Dẫn tôi đến nhé", "missing_destination", None, processing_path="scoring"),
        item("nc_48", "negation_and_control", "Đã tới nơi chưa bạn", "ask_status", "status", processing_path="scoring"),
        item("nc_49", "negation_and_control", "Đang đi đâu vậy robot", "ask_status", "status", processing_path="scoring"),
        item("nc_50", "negation_and_control", "Còn bao xa nữa vậy", "ask_status", "status", processing_path="scoring"),
    ]
    assert len(neg_ctrl_items) == 50, f"negation_and_control len={len(neg_ctrl_items)}"
    items.extend(neg_ctrl_items)

    # =========================================================================
    # 7. OUT_OF_SCOPE (50 câu ngoài phạm vi hỗ trợ -> unknown, action=None)
    # =========================================================================
    oos_texts = [
        "Hôm nay thời tiết Hà Nội thế nào",
        "Ngày mai trời có mưa không bạn",
        "Chuyến bay VN215 có bị trễ không",
        "Giá vé đi Đà Nẵng bao nhiêu tiền",
        "Đặt giúp tôi một chiếc taxi về trung tâm",
        "Khách sạn nào gần đây giá rẻ",
        "Hộ chiếu hết hạn có bay được không",
        "Mang chất lỏng trên máy bay tối đa bao nhiêu ml",
        "Tỷ giá yên Nhật hôm nay bao nhiêu",
        "Đội tuyển Việt Nam tối nay mấy giờ đá",
        "Kể cho tôi một câu chuyện cười đi",
        "Bạn tên là gì và bao nhiêu tuổi",
        "Bạn có người yêu chưa vậy",
        "Hai cộng hai bằng mấy thế",
        "Thủ đô của nước Pháp là gì",
        "Hát cho tôi nghe một bài hát",
        "Bật nhạc thư giãn lên giúp tôi",
        "Gọi điện thoại cho người nhà giúp tôi",
        "Tôi bị mất hộ chiếu phải báo ai",
        "Thủ tục xin visa du lịch Nhật Bản",
        "Cân nặng hành lý xách tay tối đa mấy cân",
        "Mua sim điện thoại Việt Nam ở quầy nào",
        "Có dịch vụ gửi xe máy qua đêm không",
        "Bệnh viện gần đây nhất cách bao xa",
        "Thuốc chống say máy bay mua ở đâu",
        "Pin dự phòng dung lượng bao nhiêu được mang lên",
        "Cửa hàng miễn thuế bán nước hoa không",
        "Đặt trước suất ăn chay trên máy bay",
        "Tích lũy dặm bay Bông Sen Vàng thế nào",
        "Khu vực hút thuốc nằm ở tầng nào",
        "Có xe buýt đi trung tâm thành phố không",
        "Trạm tàu điện ngầm cách đây bao xa",
        "Thời gian bay từ đây tới Sài Gòn bao lâu",
        "Hãng hàng không nào ít bị hoãn nhất",
        "Khai báo hải quan điện tử làm sao",
        "Có khu vui chơi cho trẻ em không",
        "Ghế massage ở tầng hai giá bao nhiêu",
        "Dịch vụ bọc màng co vali bao nhiêu tiền",
        "Tôi quên điện thoại trên ghế chờ rồi",
        "Tài xế đón khách ở cột số mấy",
        "Chứng khoán hôm nay tăng hay giảm",
        "Giá vàng SJC sáng nay thế nào",
        "Tin tức thể thao mới nhất hôm nay",
        "Dịch câu này sang tiếng Anh giúp tôi",
        "Viết giúp tôi một đoạn email xin nghỉ phép",
        "Lập trình Python học từ đâu thì tốt",
        "Món phở Hà Nội nấu như thế nào",
        "Cuối tuần này có phim gì hay chiếu rạp",
        "Abcxyz lảm nhảm thử nghiệm nhiễu",
        "Một hai ba bốn năm sáu bảy",
    ]
    assert len(oos_texts) == 50
    for idx, txt in enumerate(oos_texts, 1):
        items.append(item(f"oos_{idx:02d}", "out_of_scope", txt, "unknown", None, processing_path="scoring"))

    assert len(items) == 400, f"Expected 400 total items, got {len(items)}"
    return items


def validate_and_split(items):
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

    # 1. Check duplicates & schema
    seen_texts = set()
    clean_intents_covered = set()
    for it in items:
        key = ' '.join(it['text'].strip().lower().split())
        assert key not in seen_texts, f"Duplicate text detected: {it['text']!r}"
        seen_texts.add(key)
        assert it['expected_intent'] in valid_intents, f"Invalid intent: {it['expected_intent']}"
        for ai in it['acceptable_intents']:
            assert ai in valid_intents, f"Invalid acceptable intent: {ai}"
        if it['expected_target'] is not None:
            assert it['expected_target'] in valid_places, f"Invalid target: {it['expected_target']}"
        if it['expected_category'] is not None:
            assert it['expected_category'] in valid_cats, f"Invalid category: {it['expected_category']}"
        if it['bucket'] == 'clean_in_domain':
            clean_intents_covered.add(it['expected_intent'])

    all_23 = {it['name'] for it in intents_cfg['intents']}
    assert clean_intents_covered == all_23, f"Missing intents in clean_in_domain: {all_23 - clean_intents_covered}"

    # 2. Cross-bucket root_family grouping so variants of the same root word/sentence
    #    NEVER appear in both dev and test!
    family_map = {
        # Typo families linked across clean + missing + extra + wrong
        "c_wc_2": "fam_toilet", "m_01": "fam_toilet", "m_31": "fam_toilet", "e_01": "fam_toilet", "e_31": "fam_toilet", "w_01": "fam_toilet", "w_28": "fam_toilet",
        "c_wc_3": "fam_restroom", "m_02": "fam_restroom", "m_29": "fam_restroom", "e_02": "fam_restroom", "e_29": "fam_restroom", "w_02": "fam_restroom", "w_29": "fam_restroom",
        "c_bag_1": "fam_baggage", "m_03": "fam_baggage", "m_28": "fam_baggage", "e_03": "fam_baggage", "w_03": "fam_baggage",
        "c_gate_5": "fam_boarding", "m_04": "fam_boarding", "m_32": "fam_boarding", "e_04": "fam_boarding", "e_32": "fam_boarding", "w_04": "fam_boarding", "w_32": "fam_boarding",
        "c_info_4": "fam_information", "m_05": "fam_information", "m_30": "fam_information", "e_05": "fam_information", "e_30": "fam_information", "w_05": "fam_information", "w_30": "fam_information",
        "c_food_4": "fam_food_court", "m_06": "fam_food_court", "e_06": "fam_food_court", "w_06": "fam_food_court",
        "c_bag_3": "fam_bag_claim", "m_07": "fam_bag_claim", "e_07": "fam_bag_claim", "w_07": "fam_bag_claim",
        "c_chk_2": "fam_checkin", "m_08": "fam_checkin", "e_08": "fam_checkin", "w_08": "fam_checkin",
        "c_greet_4": "fam_hello", "m_09": "fam_hello", "e_09": "fam_hello", "w_09": "fam_hello",
        "c_thanks_4": "fam_thanks", "m_10": "fam_thanks", "e_10": "fam_thanks", "w_10": "fam_thanks",
        "c_greet_3": "fam_robot", "m_11": "fam_robot", "e_11": "fam_robot", "w_11": "fam_robot", "w_31": "fam_robot",
        "c_pause_2": "fam_khoan", "m_12": "fam_khoan", "e_12": "fam_khoan", "w_12": "fam_khoan",
        "c_wc_4": "fam_phong_wc", "m_13": "fam_phong_wc", "e_13": "fam_phong_wc", "w_13": "fam_phong_wc",
        "c_chg_1": "fam_thoai", "m_14": "fam_thoai", "e_14": "fam_thoai", "w_14": "fam_thoai",
        "c_info_1": "fam_thong_tin", "m_15": "fam_thong_tin", "e_15": "fam_thong_tin", "w_15": "fam_thong_tin", "m_35": "fam_thong_tin", "e_35": "fam_thong_tin", "w_35": "fam_thong_tin",
        "c_cap_2": "fam_huong_dan", "m_16": "fam_huong_dan", "e_16": "fam_huong_dan", "w_16": "fam_huong_dan", "m_50": "fam_huong_dan",
        "c_atm_3": "fam_ngoai_te", "m_17": "fam_ngoai_te", "e_17": "fam_ngoai_te", "w_17": "fam_ngoai_te",
        "c_stat_3": "fam_trang_thai", "m_18": "fam_trang_thai", "e_18": "fam_trang_thai", "w_18": "fam_trang_thai",
        "c_rep_4": "fam_lo_trinh", "m_19": "fam_lo_trinh", "e_19": "fam_lo_trinh", "w_19": "fam_lo_trinh",
        "m_20": "fam_doi_huong", "e_20": "fam_doi_huong", "w_20": "fam_doi_huong",
        "nc_23": "fam_nhiem_vu", "m_21": "fam_nhiem_vu", "e_21": "fam_nhiem_vu", "w_21": "fam_nhiem_vu",
        "nc_22": "fam_huy_chuyen", "m_22": "fam_huy_chuyen", "e_22": "fam_huy_chuyen", "w_22": "fam_huy_chuyen",
        "c_guide_3": "fam_chi_duong", "m_23": "fam_chi_duong", "e_23": "fam_chi_duong", "w_23": "fam_chi_duong",
        "m_24": "fam_buoi_chieu", "e_24": "fam_buoi_chieu", "w_24": "fam_buoi_chieu",
        "m_25": "fam_an_nhanh", "e_25": "fam_an_nhanh", "w_25": "fam_an_nhanh",
        "c_thanks_1": "fam_cam_on_nhieu", "m_26": "fam_cam_on_nhieu", "e_26": "fam_cam_on_nhieu", "w_26": "fam_cam_on_nhieu",
        "c_resume_1": "fam_chung_ta", "m_27": "fam_chung_ta", "e_27": "fam_chung_ta", "w_27": "fam_chung_ta",
        "c_thanks_3": "fam_thank_you", "e_28": "fam_thank_you",
        "c_wifi_2": "fam_wifi", "m_33": "fam_wifi", "e_33": "fam_wifi", "w_33": "fam_wifi",
        "c_gate_2": "fam_cong_loc", "m_34": "fam_cong_loc", "e_34": "fam_cong_loc", "w_34": "fam_cong_loc",
        "c_pause_1": "fam_dung_lai", "m_36": "fam_dung_lai", "e_36": "fam_dung_lai", "w_36": "fam_dung_lai",
        "c_resume_2": "fam_tiep_tuc", "m_37": "fam_tiep_tuc", "e_37": "fam_tiep_tuc", "w_37": "fam_tiep_tuc",
        "c_sec_1": "fam_an_ninh", "m_38": "fam_an_ninh", "e_38": "fam_an_ninh", "w_38": "fam_an_ninh",
        "m_39": "fam_hanh_ly", "e_39": "fam_hanh_ly", "w_39": "fam_hanh_ly",
        "c_home_1": "fam_tram_sac", "m_40": "fam_tram_sac", "e_40": "fam_tram_sac", "w_40": "fam_tram_sac",
        "c_atm_1": "fam_atm", "m_41": "fam_atm", "e_41": "fam_atm", "w_41": "fam_atm",
        "c_atm_2": "fam_rut_tien", "m_42": "fam_rut_tien", "e_42": "fam_rut_tien", "w_42": "fam_rut_tien",
        "c_food_1": "fam_an_uong", "m_43": "fam_an_uong", "e_43": "fam_an_uong", "w_43": "fam_an_uong",
        "m_44": "fam_khat_nuoc", "e_44": "fam_khat_nuoc", "w_44": "fam_khat_nuoc",
        "c_bag_4": "fam_vali", "m_45": "fam_vali", "e_45": "fam_vali", "w_45": "fam_vali",
        "c_chg_3": "fam_sac_pin", "m_46": "fam_sac_pin", "e_46": "fam_sac_pin", "w_46": "fam_sac_pin",
        "c_hrs_1": "fam_mo_cua", "m_47": "fam_mo_cua", "e_47": "fam_mo_cua", "w_47": "fam_mo_cua",
        "c_time_3": "fam_may_gio", "m_48": "fam_may_gio", "e_48": "fam_may_gio", "w_48": "fam_may_gio",
        "c_bye_1": "fam_tam_biet", "m_49": "fam_tam_biet", "e_49": "fam_tam_biet", "w_49": "fam_tam_biet",
        "c_greet_1": "fam_chao_ban", "e_50": "fam_chao_ban", "w_50": "fam_chao_ban",
    }
    for it in items:
        if it['group_id'] in family_map:
            it['group_id'] = family_map[it['group_id']]

    # Group items atomically by group_id, then solve balanced 300 dev / 100 test split with fixed seed
    grp_map = defaultdict(list)
    for it in items:
        grp_map[it['group_id']].append(it)

    rng = random.Random(SEED)
    # Partition groups into multi-item (shared typo families) and singletons per bucket
    multi_gids = sorted([g for g, rows in grp_map.items() if len(rows) > 1])
    rng.shuffle(multi_gids)

    test_gids = set()
    test_bucket_counts = Counter()
    target_bucket_test = {
        'clean_in_domain': 25,
        'missing_char': 13,
        'extra_char': 12,
        'wrong_char': 13,
        'near_homograph': 12,
        'negation_and_control': 13,
        'out_of_scope': 12,
    }

    # First assign ~25% of multi-item families to test so missing/extra/wrong get ~12-13 test items
    for g in multi_gids:
        rows = grp_map[g]
        b_add = Counter(r['bucket'] for r in rows)
        if all(test_bucket_counts[b] + c <= target_bucket_test[b] for b, c in b_add.items()):
            test_gids.add(g)
            test_bucket_counts.update(b_add)

    # Next top up each bucket with singleton groups to hit exact target_bucket_test (total = 100)
    single_by_bucket = defaultdict(list)
    for g, rows in grp_map.items():
        if len(rows) == 1:
            single_by_bucket[rows[0]['bucket']].append(g)

    for b in sorted(target_bucket_test.keys()):
        need = target_bucket_test[b] - test_bucket_counts[b]
        cand = sorted(single_by_bucket[b])
        rng.shuffle(cand)
        for g in cand[:need]:
            test_gids.add(g)
            test_bucket_counts[b] += 1

    # If any bucket still needs 1-2 items (due to multi-item families only in typo buckets),
    # adjust total test count cleanly to exact 100 via remaining singletons if needed
    cur_test = sum(len(grp_map[g]) for g in test_gids)
    if cur_test != 100:
        rem_singles = [
            g for g, rows in sorted(grp_map.items())
            if len(rows) == 1 and g not in test_gids and rows[0]['bucket'] in ('clean_in_domain', 'near_homograph', 'negation_and_control', 'out_of_scope')
        ]
        rng.shuffle(rem_singles)
        for g in rem_singles[: (100 - cur_test)]:
            test_gids.add(g)

    dev_groups, test_groups = set(), set()
    for g, rows in grp_map.items():
        sp = 'test' if g in test_gids else 'dev'
        for r in rows:
            r['split'] = sp
        (test_groups if sp == 'test' else dev_groups).add(g)

    assert len(dev_groups & test_groups) == 0, "Group leakage detected between dev and test!"

    # Assign sequential IDs
    for idx, it in enumerate(items, 1):
        it['id'] = f"U{idx:03d}"

    dev_n = sum(1 for it in items if it['split'] == 'dev')
    test_n = sum(1 for it in items if it['split'] == 'test')
    assert dev_n == 300 and test_n == 100, f"Split mismatch: dev={dev_n}, test={test_n}"

    return {
        "metadata": {
            "version": "1.0",
            "seed": SEED,
            "catalog": "places_sim.json",
            "intents_file": "intents.json",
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
    items = build_raw_items()
    dataset = validate_and_split(items)
    with open(OUT_DATASET_PATH, 'w', encoding='utf-8') as f:
        json.dump(dataset, f, ensure_ascii=False, indent=2)
    print("Dataset generated and validated successfully:", OUT_DATASET_PATH)
    print(json.dumps(dataset['metadata'], ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
