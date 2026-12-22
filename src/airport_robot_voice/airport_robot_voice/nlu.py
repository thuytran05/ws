#!/usr/bin/env python3
"""
nlu.py — Lõi hiểu ngôn ngữ tiếng Việt offline, thuần Python, không phụ thuộc LLM.
Xử lý:
- Chuẩn hóa tiếng Việt thống nhất (NFC -> chữ thường -> bỏ dấu câu -> bỏ đúng 5 dấu thanh,
  giữ nguyên â, ă, ê, ô, ơ, ư và đ).
- Đọc số và mã cổng theo ngữ cảnh: 'a ba', 'bê một', 'bê hai', 'cổng số mười lăm', 'a tư'.
- Ranh giới từ trọn vẹn (word boundary): chống A123 bị cắt thành A12, alias A1 không khớp A10.
- Kiểm tra tính tồn tại của địa điểm trong danh mục trước khi phát lệnh điều hướng.
- Nhận diện phủ định: 'đừng dẫn...', 'không dừng lại' (không pause), 'không cần nữa' (cancel).
- Nhận diện câu đa đích (ambiguous): 'A1 hay A2' -> thông báo yêu cầu chưa rõ.
- Nhận diện câu thiếu đích: 'Dẫn tôi đến...' -> thông báo ngắn, kết thúc lượt, không pending slot.
- Phân biệt intent thông tin (wifi, sạc, giờ, chào, cảm ơn, help) và intent dẫn đường.
- Hỗ trợ chọn nhóm địa điểm (category: 'toilet') theo thuật toán đường đi.
"""

import json
import math
import re
import time
import unicodedata

# Dấu thanh điệu tiếng Việt (huyền, sắc, ngã, hỏi, nặng) trong Unicode tổ hợp (NFD)
_TONE_MARKS = {0x0300, 0x0301, 0x0303, 0x0309, 0x0323}

# Bảng ánh xạ chữ cái và chữ số đọc bằng tiếng Việt (đã chuẩn hóa chỉ bỏ dấu thanh)
_SPOKEN_LETTERS_GATE = {
    'a': 'a',
    'b': 'b',
    'bê': 'b',
    'c': 'c',
    'xê': 'c',
    'cê': 'c',
    'd': 'd',
    'đê': 'd',
    'dê': 'd',
}

# Khi đứng độc lập không có tiền tố "cổng/cửa/gate", không ánh xạ "đê/dê" để tránh nhầm từ "để"
_SPOKEN_LETTERS_STANDALONE = {
    'a': 'a',
    'b': 'b',
    'bê': 'b',
    'c': 'c',
    'xê': 'c',
    'cê': 'c',
    'd': 'd',
}

_SPOKEN_DIGITS = {
    'không': '0',
    'môt': '1',
    'hai': '2',
    'ba': '3',
    'bôn': '4',
    'tư': '4',
    'năm': '5',
    'lăm': '5',
    'sau': '6',
    'bay': '7',
    'tam': '8',
    'chin': '9',
}

_SPOKEN_TEEN_UNITS = {
    'môt': '1',
    'hai': '2',
    'ba': '3',
    'bôn': '4',
    'tư': '4',
    'năm': '5',
    'lăm': '5',
    'sau': '6',
    'bay': '7',
    'tam': '8',
    'chin': '9',
}

_TEEN_UNIT_ALT = 'môt|hai|ba|bôn|tư|năm|lăm|sau|bay|tam|chin'
_NUM_EXPR_ALL = rf'(?:mươi\s+(?:{_TEEN_UNIT_ALT})|mươi|không|{_TEEN_UNIT_ALT}|\d{{1,2}})'
# Không cho "không" khi đứng độc lập sau chữ cái để tránh "à không" -> "a0"
_NUM_EXPR_POSITIVE = rf'(?:mươi\s+(?:{_TEEN_UNIT_ALT})|mươi|{_TEEN_UNIT_ALT}|\d{{1,2}})'

_RE_GATE_LETTER_NUM = re.compile(
    rf'\b(công|cưa|gate)\s+(?:sô\s+)?(a|b|bê|c|xê|cê|d|đê|dê)\s+({_NUM_EXPR_ALL})\b'
)
_RE_GATE_SO_JOINED = re.compile(r'\b(công|cưa|gate)\s+sô\s+([a-d]\d{1,2})\b')
_RE_GATE_NUM_ONLY = re.compile(rf'\b(công|cưa|gate)\s+(?:sô\s+)?({_NUM_EXPR_ALL})\b')
_RE_STANDALONE_LETTER_NUM = re.compile(
    rf'\b(a|b|bê|c|xê|cê|d)\s+({_NUM_EXPR_POSITIVE})\b'
)


def strip_tones(text: str) -> str:
    """Loại bỏ đúng 5 dấu thanh điệu tiếng Việt (huyền, sắc, ngã, hỏi, nặng),
    giữ nguyên các chữ cái â, ă, ê, ô, ơ, ư và đ.
    """
    nfd = unicodedata.normalize('NFD', text or '')
    kept = ''.join(c for c in nfd if ord(c) not in _TONE_MARKS)
    return unicodedata.normalize('NFC', kept)


def normalize(text: str) -> str:
    """Chuẩn hóa chuỗi cơ bản: NFC, chữ thường, thay dấu câu bằng khoảng trắng, chuẩn khoảng trắng."""
    text = unicodedata.normalize('NFC', text or '').lower().strip()
    text = re.sub(r'[^\w\s]|_', ' ', text, flags=re.UNICODE)
    return re.sub(r'\s+', ' ', text).strip()


def clean(text: str) -> str:
    """Hàm chuẩn hóa văn bản tiếng Việt thống nhất toàn NLU:
    1. Chuẩn hóa Unicode NFC.
    2. Chuyển chữ thường.
    3. Thay dấu câu và ký tự không phù hợp bằng khoảng trắng.
    4. Chuẩn hóa khoảng trắng.
    5. Chỉ loại bỏ 5 dấu thanh tiếng Việt (sắc, huyền, hỏi, ngã, nặng).
    6. Giữ nguyên các chữ cái â, ă, ê, ô, ơ, ư và đ.
    """
    return strip_tones(normalize(text))


def _parse_spoken_number(expr: str) -> str:
    """Chuyển biểu thức số tiếng Việt (đã chuẩn hóa bỏ dấu thanh) sang chữ số."""
    parts = expr.split()
    if len(parts) == 1:
        tok = parts[0]
        if tok.isdigit():
            return tok
        if tok == 'mươi':
            return '10'
        return _SPOKEN_DIGITS[tok]
    if len(parts) == 2 and parts[0] == 'mươi':
        return '1' + _SPOKEN_TEEN_UNITS[parts[1]]
    return expr


def expand_spoken_codes(text: str) -> str:
    """Chuyển các cách đọc mã cổng/số tiếng Việt sang dạng chuẩn hóa chỉ bỏ dấu thanh.
    Chỉ thay thế trong ngữ cảnh mã cổng để tránh làm biến dạng từ tiếng Việt thông thường
    (như 'từ', 'để', 'máy bay', 'một chút', 'không').
    VD: 'cổng a ba' -> 'công a3', 'cổng bê một' -> 'công b1', 'cổng số mười lăm' -> 'công 15'.
    """
    t = clean(text)

    # 1. Tiền tố cổng + (tùy chọn "số") + chữ cái + số đọc bằng lời/chữ số
    t = _RE_GATE_LETTER_NUM.sub(
        lambda m: f'{m.group(1)} {_SPOKEN_LETTERS_GATE[m.group(2)]}{_parse_spoken_number(m.group(3))}',
        t,
    )

    # 2. Tiền tố cổng + "số" + mã chữ-số đã ghép sẵn (VD: 'cổng số A3' -> 'công a3')
    t = _RE_GATE_SO_JOINED.sub(r'\1 \2', t)

    # 3. Tiền tố cổng + (tùy chọn "số") + số cổng (VD: 'cổng số mười lăm' -> 'công 15')
    t = _RE_GATE_NUM_ONLY.sub(
        lambda m: f'{m.group(1)} {_parse_spoken_number(m.group(2))}',
        t,
    )

    # 4. Cặp chữ cái + số dương đứng độc lập (VD: 'a ba' -> 'a3', 'bê hai' -> 'b2', 'a 3' -> 'a3')
    t = _RE_STANDALONE_LETTER_NUM.sub(
        lambda m: f'{_SPOKEN_LETTERS_STANDALONE[m.group(1)]}{_parse_spoken_number(m.group(2))}',
        t,
    )
    return t


_STOPWORDS_RAW = """
ơi anh chị em à ạ nhé nhỉ ha hả cho hỏi là gì có không được
bạn tôi mình chúng ta robot này đó kia thế nào đâu ở vậy giúp xin một chút
đây thì và hay hoặc đến từ của với về các những rất quá ấy như nếu
sẽ đã đang rồi muốn cần nên phải luôn chỉ cũng cả mọi tất cả tớ
nha nè vâng dạ ừ trước sau ra vào lên xuống đi tới nơi chỗ cứ
"""
STOPWORDS = set(clean(w) for w in _STOPWORDS_RAW.split())

_RE_GATE_SLOT = re.compile(r'\b(công|cưa|gate)\s+(?:[a-d][1-9]\d?|[1-9]\d?)\b')
_RE_BARE_GATE_SLOT = re.compile(r'\b[a-d][1-9]\d?\b')


def delexicalize_gate_codes(text: str) -> str:
    """Chuyển các mã cổng cụ thể (đã mở rộng dạng đọc nói) về token khung _gate_
    để việc chấm điểm ý định không phụ thuộc vào việc mã cổng đó có nằm trong câu mẫu hay không."""
    expanded = expand_spoken_codes(text)
    expanded = _RE_GATE_SLOT.sub(r'\1 _gate_', expanded)
    expanded = _RE_BARE_GATE_SLOT.sub('_gate_', expanded)
    return expanded


def tokenize(text: str):
    return [w for w in clean(text).split() if w]


def content_words(text: str):
    return [w for w in tokenize(text) if w not in STOPWORDS]


def intent_content_words(text: str):
    return [w for w in delexicalize_gate_codes(text).split() if w and w not in STOPWORDS]


SUPPORTED_CATEGORY_POLICIES = frozenset({'shortest_path'})


class NluEngine:
    def __init__(self, intents_file: str, places_file: str):
        with open(intents_file, 'r', encoding='utf-8') as f:
            self.cfg = json.load(f)
        with open(places_file, 'r', encoding='utf-8') as f:
            self.places_data = json.load(f)

        self.places = self.places_data.get('places', {})
        self.categories = self.places_data.get('categories', {})
        self.services = self.places_data.get('services', {})

        self.threshold = float(self.cfg.get('threshold', 80.0))
        self.boost_alpha = float(self.cfg.get('boost_alpha', 20.0))
        self.fallback = self.cfg.get('fallback_response',
                                     'Xin lỗi, tôi chưa hiểu ý bạn. Bạn có thể hỏi về cổng máy bay, quầy thủ tục hoặc nhà vệ sinh.')

        self._build_vocab()
        self._build_alias_map()

    def reload_places(self, places_data: dict):
        """Nạp lại danh mục điểm đến và làm mới cache alias khi admin cập nhật catalog."""
        if not isinstance(places_data, dict):
            return
        self.places_data = places_data
        self.places = places_data.get('places', {})
        self.categories = places_data.get('categories', {})
        self.services = places_data.get('services', {})
        self._build_alias_map()

    def _build_vocab(self):
        intents = self.cfg['intents']
        n = len(intents)

        for it in intents:
            vocab = set()
            for ex in it['examples']:
                vocab.update(intent_content_words(ex))
            for kw in it.get('boost_keywords', []):
                vocab.update(intent_content_words(kw))
            it['_vocab'] = vocab
            it['_boost_norm'] = [clean(k) for k in it.get('boost_keywords', [])]

        df = {}
        for it in intents:
            for w in it['_vocab']:
                df[w] = df.get(w, 0) + 1

        self.idf = {w: math.log((1 + n) / (1 + d)) + 1.0 for w, d in df.items()}

    def _build_alias_map(self):
        self.alias_map = {}
        # Alias từ các địa điểm cụ thể
        for key, p in self.places.items():
            names = [key, p.get('name', '')] + p.get('aliases', [])
            for name in names:
                norm_name = clean(str(name))
                if norm_name:
                    self.alias_map[norm_name] = {'type': 'place', 'key': key}

        # Alias từ danh mục
        for cat_key, cat in self.categories.items():
            names = [cat_key, cat.get('name', '')] + cat.get('aliases', [])
            for name in names:
                norm_name = clean(str(name))
                if norm_name:
                    self.alias_map[norm_name] = {'type': 'category', 'key': cat_key}

    def _word_weight(self, w):
        return self.idf.get(w, 1.0)

    def _score_one(self, query_words, vocab):
        if not query_words:
            return 0.0
        matched = sum(self._word_weight(w) for w in query_words if w in vocab)
        total = sum(self._word_weight(w) for w in query_words)
        return 100.0 * matched / total if total else 0.0

    def score_intent(self, words, norm_query, it):
        vocab = it['_vocab']
        boost = it['_boost_norm']

        base = self._score_one(words, vocab)
        matched_boost = [kw for kw in boost if kw and re.search(r'\b' + re.escape(kw) + r'\b', norm_query)]
        if matched_boost:
            max_boost_len = max(len(kw.split()) for kw in matched_boost)
            return base + (max_boost_len * self.boost_alpha)
        return base

    def match_intent(self, raw: str):
        norm = clean(raw)
        words = intent_content_words(raw)

        # Chấm điểm toàn bộ 23 ý định; chọn điểm cao nhất.
        # Quy tắc phá hòa tất định khi điểm bằng nhau tuyệt đối (sai số <= 1e-9):
        # ưu tiên chỉ số khai báo nhỏ hơn trong intents.json (không dùng priority).
        scored = [
            (idx, it, self.score_intent(words, norm, it))
            for idx, it in enumerate(self.cfg['intents'])
        ]
        scored.sort(key=lambda item: (-round(item[2], 9), item[0]))
        _, best, best_score = scored[0]
        return best, best_score

    # ------------------------------------------------------------------
    # Trích xuất địa điểm, danh mục và phát hiện đa đích (ambiguity)
    # ------------------------------------------------------------------
    def extract_all_targets(self, raw: str):
        """Trích xuất toàn bộ đích được đề cập trong câu:
        - Dùng ranh giới từ r'\b' chặt chẽ trên chuỗi chuẩn hóa bỏ dấu thanh.
        - Trả về danh sách dict: [{'type': 'place'|'category', 'key': ..., 'matched_text': ...}]
        """
        expanded = expand_spoken_codes(raw)
        found_targets = []
        seen_keys = set()
        matched_spans = []

        # 1. Tìm cổng theo mã quy chuẩn: A1, A2, A3, A4, B1, B2, C1...
        gate_pattern = r'\b(?:công|cưa|gate)?\s*([a-d])(\d{1,2})\b'
        for m in re.finditer(gate_pattern, expanded):
            letter = m.group(1).lower()
            num = m.group(2)
            gate_code = f'{letter.upper()}{num}'
            place_key = f'gate_{letter}{num}'
            matched_spans.append(m.span())
            if place_key not in seen_keys:
                seen_keys.add(place_key)
                found_targets.append({
                    'type': 'place',
                    'key': place_key,
                    'gate_code': gate_code,
                    'exists': place_key in self.places,
                    'matched_text': m.group(0)
                })

        # Cổng chỉ có số: ví dụ 'cổng 15', 'cửa 15', 'gate 15'
        num_gate_pattern = r'\b(?:công|cưa|gate)\s+(\d{1,2})\b'
        for m in re.finditer(num_gate_pattern, expanded):
            num = m.group(1)
            gate_code = num
            place_key = f'gate_{num}'
            matched_spans.append(m.span())
            if place_key not in seen_keys:
                seen_keys.add(place_key)
                found_targets.append({
                    'type': 'place',
                    'key': place_key,
                    'gate_code': gate_code,
                    'exists': place_key in self.places,
                    'matched_text': m.group(0)
                })

        # 2. Tìm theo alias map (sắp xếp dài trước ngắn sau, khớp theo token ranh giới từ)
        for alias, info in sorted(self.alias_map.items(), key=lambda x: len(x[0]), reverse=True):
            pattern = rf'\b{re.escape(alias)}\b'
            for m in re.finditer(pattern, expanded):
                span = m.span()
                # Nếu span này nằm bên trong một span dài hơn đã khớp trước, bỏ qua
                if any(ex[0] <= span[0] and span[1] <= ex[1] for ex in matched_spans):
                    continue
                matched_spans.append(span)
                k = info['key']
                if k not in seen_keys:
                    seen_keys.add(k)
                    found_targets.append({
                        'type': info['type'],
                        'key': k,
                        'exists': (k in self.places if info['type'] == 'place' else k in self.categories),
                        'matched_text': alias
                    })

        # 3. Kiểm tra các số cổng không hợp lệ / ngoài tầm (ví dụ A123, B999...)
        invalid_gate_pattern = r'\b(?:công|cưa|gate)?\s*([a-z])(\d{3,})\b'
        for m in re.finditer(invalid_gate_pattern, expanded):
            bad_code = f'{m.group(1).upper()}{m.group(2)}'
            bad_key = f'gate_{m.group(1).lower()}{m.group(2)}'
            matched_spans.append(m.span())
            if bad_key not in seen_keys:
                seen_keys.add(bad_key)
                found_targets.append({
                    'type': 'place',
                    'key': bad_key,
                    'gate_code': bad_code,
                    'exists': False,
                    'matched_text': m.group(0)
                })

        # 4. Nếu có cả điểm cụ thể và danh mục cha của điểm đó (ví dụ toilet_1 và toilet), giữ lại điểm cụ thể
        specific_cats = {self.places[t['key']].get('category') for t in found_targets if t['type'] == 'place' and t['key'] in self.places}
        filtered = [t for t in found_targets if not (t['type'] == 'category' and t['key'] in specific_cats)]
        return filtered

    # ------------------------------------------------------------------
    # Kiểm tra phủ định
    # ------------------------------------------------------------------
    def check_negation(self, raw: str):
        """Phân biệt phủ định trên chuỗi chuẩn hóa chỉ bỏ dấu thanh cho cả 5 nhóm hành động
        (cancel, replace, resume, pause, navigate):
        - Negated cancel: 'đừng hủy chuyến', 'không hủy chuyến', 'đừng hủy' -> True, 'negated_cancel'
        - Negated replace: 'đừng đổi sang...', 'không đổi sang...', 'thôi không đổi nữa' -> True, 'negated_replace'
        - Negated resume: 'đừng tiếp tục', 'không tiếp tục', 'đừng đi tiếp' -> True, 'negated_resume'
        - Negated pause: 'không dừng lại', 'đừng dừng', 'đừng tạm dừng' -> True, 'negated_pause'
        - Cancel hợp lệ: 'không cần nữa', 'không đi nữa', 'thôi không đi', 'hủy chuyến' -> True, 'cancel'
        - Negated navigate / dừng dẫn: 'đừng dẫn...', 'không muốn đến...', 'dừng dẫn tôi đến...' -> True, 'negated_nav'

        Nguyên tắc an toàn:
        - Không chặn máy móc mọi câu chứa 'không' (VD 'không cần nữa' vẫn hủy chuyến, câu hỏi '... không?' vẫn giữ nguyên).
        - Phủ định lệnh hủy/đổi/tiếp tục/tạm dừng được xét trước lệnh hủy để 'đừng hủy chuyến' không kích hoạt hủy.
        - Giữ 'dưng' tách khỏi 'đưng' ở vị trí từ phủ định; giữ 'cho' tách khỏi 'chơ'.
        - 'chớ' và 'chờ' trùng thành 'chơ': khi ghép trực tiếp với động từ hành động, ưu tiên chặn và yêu cầu xác nhận.
        """
        norm = clean(raw)
        neg_prefix = r'(?:kh[ôo]ng(?:\s+(?:mu[ôo]n|c[âa]n|n[êe]n))?|đ[ưu]ng|dung|chơ)'

        # 1. Phủ định hủy chuyến (phải kiểm tra trước nhánh cancel để 'đừng hủy chuyến' không thành cancel!)
        if re.search(
            rf'\b{neg_prefix}\s+huy(?:\s+(?:chuy[êe]n|nhi[êe]m\s+vu|[đd]i))?\b',
            norm,
        ):
            return True, 'negated_cancel'

        # 2. Phủ định đổi đích (phải kiểm tra trước nhánh cancel để 'thôi không đổi nữa' / 'không cần đổi...' không thành cancel!)
        if re.search(
            rf'\b{neg_prefix}\s+(?:'
            r'[đd][ôo]i(?:\s+(?:sang|[đd]i[êe]m\s+[đd][êe]n|[đd]ich|h(?:ươ|uơ|ưo|uo)ng|l[ôo]\s+trinh|n[ưu]a))?|'
            r'chuy[êe]n\s+(?:sang|h(?:ươ|uơ|ưo|uo)ng)|'
            r'thay\s+[đd][ôo]i(?:\s+(?:[đd]i[êe]m\s+[đd][êe]n|[đd]ich|l[ôo]\s+trinh))?'
            r')\b',
            norm,
        ):
            return True, 'negated_replace'

        # 3. Phủ định tiếp tục di chuyển
        if re.search(
            rf'\b{neg_prefix}\s+(?:ti[êe]p\s+tuc|[đd]i\s+ti[êe]p)\b',
            norm,
        ):
            return True, 'negated_resume'

        # 4. Phủ định dừng lại / tạm dừng (Không được biến thành pause kể cả khi thiếu dấu như 'khong dung lai'!)
        if re.search(
            rf'\b{neg_prefix}\s+(?:d[ưu]ng(?:\s+lai)?|đ[ưu]ng\s+lai|tam\s+d[ưu]ng|pause|chơ|đơi)\b',
            norm,
        ):
            return True, 'negated_pause'

        # 5. Lệnh hủy chuyến hợp lệ (Cancel) — không nuốt cụm 'không cần đến/tới/về...'
        if re.search(
            r'\b(kh[ôo]ng\s+c[âa]n\s+n[ưu]a|kh[ôo]ng\s+[đd]i\s+n[ưu]a|th[ôo]i\s+kh[ôo]ng\s+[đd]i|'
            r'huy\s+chuy[êe]n|huy\s+nhi[êe]m\s+vu|kh[ôo]ng\s+c[âa]n\s+d[âa]n|'
            r'kh[ôo]ng\s+c[âa]n(?!\s+(?:[đd][êe]n|t[ơo]i|v[êe])))\b',
            norm,
        ):
            return True, 'cancel'

        # 6. Phủ định dẫn đường hoặc yêu cầu dừng/ngừng dẫn đường ('dừng dẫn tôi đến cổng A3')
        if re.search(
            rf'\b{neg_prefix}\s+(?:'
            r'd[âa]n|[đd][ưu]a|chi\s+[đd](?:ươ|uơ|ưo|uo)ng|'
            r'[đd]i\s+t[ơo]i|[đd]i\s+[đd][êe]n|[đd]i\s+theo|[đd]i\s+v[êe]|'
            r'[đd][êe]n|t[ơo]i|v[êe]\s+(?:tram|ch[ôo]\s+cu|vi\s+tri\s+sac)'
            r')\b',
            norm,
        ):
            return True, 'negated_nav'
        if re.search(r'\bkh[ôo]ng(?:\s+mu[ôo]n)?\s+[đd]i\b', norm):
            return True, 'negated_nav'
        if re.search(
            r'\b(?:d[ưu]ng|ng[ưu]ng|th[ôo]i)\s+(?:d[âa]n|[đd][ưu]a|chi\s+[đd](?:ươ|uơ|ưo|uo)ng)\b',
            norm,
        ):
            return True, 'negated_nav'

        return False, None

    # ------------------------------------------------------------------
    # Xử lý toàn diện câu thoại
    # ------------------------------------------------------------------
    def process(self, raw: str):
        raw = (raw or '').strip()
        if not raw:
            return None

        slots = {}

        # 1. Kiểm tra phủ định trước
        is_neg, neg_type = self.check_negation(raw)
        if is_neg:
            if neg_type == 'cancel':
                return {
                    'raw': raw,
                    'text': 'Tôi đã hủy chuyến đi hiện tại.',
                    'intent': 'cancel_robot',
                    'score': 100.0,
                    'action': 'cancel',
                    'target': None,
                    'category': None,
                    'selection_policy': None,
                    'slots': slots,
                    'is_valid_target': False
                }
            elif neg_type == 'negated_cancel':
                return {
                    'raw': raw,
                    'text': 'Tôi chưa hủy chuyến đi. Bạn vui lòng xác nhận lại yêu cầu của mình.',
                    'intent': 'negated_cancel',
                    'score': 95.0,
                    'action': None,
                    'target': None,
                    'category': None,
                    'selection_policy': None,
                    'slots': slots,
                    'is_valid_target': False
                }
            elif neg_type == 'negated_replace':
                return {
                    'raw': raw,
                    'text': 'Tôi chưa đổi điểm đến. Bạn vui lòng xác nhận lại điểm đến mong muốn.',
                    'intent': 'negated_replace',
                    'score': 95.0,
                    'action': None,
                    'target': None,
                    'category': None,
                    'selection_policy': None,
                    'slots': slots,
                    'is_valid_target': False
                }
            elif neg_type == 'negated_resume':
                return {
                    'raw': raw,
                    'text': 'Tôi chưa tiếp tục di chuyển. Bạn vui lòng xác nhận lại yêu cầu của mình.',
                    'intent': 'negated_resume',
                    'score': 95.0,
                    'action': None,
                    'target': None,
                    'category': None,
                    'selection_policy': None,
                    'slots': slots,
                    'is_valid_target': False
                }
            elif neg_type == 'negated_pause':
                return {
                    'raw': raw,
                    'text': 'Tôi chưa tạm dừng. Bạn vui lòng xác nhận lại yêu cầu của mình.',
                    'intent': 'negated_pause',
                    'score': 90.0,
                    'action': None,
                    'target': None,
                    'category': None,
                    'selection_policy': None,
                    'slots': slots,
                    'is_valid_target': False
                }
            elif neg_type == 'negated_nav':
                return {
                    'raw': raw,
                    'text': 'Tôi chưa thực hiện dẫn đường mới. Bạn vui lòng xác nhận lại yêu cầu của mình.',
                    'intent': 'negated_nav',
                    'score': 95.0,
                    'action': None,
                    'target': None,
                    'category': None,
                    'selection_policy': None,
                    'slots': slots,
                    'is_valid_target': False
                }

        # 2. Trích xuất các đích đến
        targets = self.extract_all_targets(raw)

        # 3. Kiểm tra đa đích (Ambiguous)
        if len(targets) > 1:
            return {
                'raw': raw,
                'text': 'Yêu cầu có nhiều điểm đến chưa rõ ràng. Bạn vui lòng chọn một điểm.',
                'intent': 'ambiguous_target',
                'score': 90.0,
                'action': None,
                'target': None,
                'category': None,
                'selection_policy': None,
                'slots': {'candidates': [t['key'] for t in targets]},
                'is_valid_target': False
            }

        # 4. So khớp intent
        intent, score = self.match_intent(raw)

        # Phát hiện tiền tố đổi đích (replace prefix) trên chuỗi chuẩn hóa thống nhất,
        # cho phép dung sai thiếu dấu chữ cái phụ trong cụm nhiều từ (VD 'doi sang', 'chuyen sang')
        # khi đã trích xuất rõ đúng một đích hợp lệ hoặc chưa tồn tại.
        norm = clean(raw)
        is_replace_prefix = bool(re.search(
            r'\b([đd][ôo]i\s+sang|[đd][ôo]i\s+[đd]i[êe]m\s+[đd][êe]n|chuy[êe]n\s+sang|'
            r'[đd][ôo]i\s+[đd]ich|[đd][ôo]i\s+h(?:ươ|uơ|ưo|uo)ng|[đd][ôo]i\s+l[ôo]\s+trinh|'
            r'thay\s+[đd][ôo]i\s+[đd]i[êe]m\s+[đd][êe]n)\b',
            norm,
        ))
        if is_replace_prefix and len(targets) == 1 and (intent is None or score < self.threshold):
            replace_it = next((it for it in self.cfg['intents'] if it.get('name') == 'replace_target'), None)
            if replace_it is not None:
                intent = replace_it
                score = max(score, self.threshold)

        # 5. Phân loại theo kết quả intent & target
        if intent is None or score < self.threshold:
            return {
                'raw': raw,
                'text': self.fallback,
                'intent': 'unknown',
                'score': score,
                'action': None,
                'target': None,
                'category': None,
                'selection_policy': None,
                'slots': slots,
                'is_valid_target': False
            }

        action = intent.get('action')
        intent_name = intent['name']

        # Xử lý các lệnh điều khiển chuyến (pause, resume, cancel, status, help)
        if action in ('pause', 'resume', 'cancel', 'status', 'help'):
            return {
                'raw': raw,
                'text': intent['responses'][0],
                'intent': intent_name,
                'score': score,
                'action': action,
                'target': None,
                'category': None,
                'selection_policy': None,
                'slots': slots,
                'is_valid_target': False
            }

        # Xử lý câu chào, cảm ơn, thời gian, wifi, tiện ích (action is None)
        if action is None:
            resp = intent['responses'][0]
            if '{time}' in resp:
                resp = resp.replace('{time}', time.strftime('%H giờ %M phút'))
            return {
                'raw': raw,
                'text': resp,
                'intent': intent_name,
                'score': score,
                'action': None,
                'target': None,
                'category': None,
                'selection_policy': None,
                'slots': slots,
                'is_valid_target': False
            }

        if is_replace_prefix and action == 'navigate':
            action = 'replace'
            intent_name = 'replace_target'

        # Xử lý hành động điều hướng (action in ('navigate', 'replace'))
        if action not in ('navigate', 'replace'):
            return {
                'raw': raw,
                'text': self.fallback,
                'intent': 'unknown',
                'score': score,
                'action': None,
                'target': None,
                'category': None,
                'selection_policy': None,
                'slots': slots,
                'is_valid_target': False
            }

        target_info = targets[0] if targets else None

        # Nếu intent đã chỉ định sẵn place hoặc category (ví dụ ask_checkin -> checkin, ask_toilet -> toilet, go_home -> home)
        if not target_info and intent.get('place'):
            target_info = {'type': 'place', 'key': intent['place'], 'exists': intent['place'] in self.places}
        elif not target_info and intent.get('category'):
            target_info = {'type': 'category', 'key': intent['category'], 'exists': intent['category'] in self.categories}

        # Nếu không có đích nào
        if not target_info:
            return {
                'raw': raw,
                'text': 'Tôi chưa xác định được điểm đến. Bạn vui lòng nói rõ điểm bạn muốn đến.',
                'intent': 'missing_destination',
                'score': score,
                'action': None,
                'target': None,
                'category': None,
                'selection_policy': None,
                'slots': slots,
                'is_valid_target': False
            }

        # Kiểm tra tính tồn tại của đích trong danh mục
        if not target_info.get('exists'):
            raw_code = target_info.get('gate_code') or target_info.get('matched_text') or target_info.get('key')
            return {
                'raw': raw,
                'text': f'Địa điểm {raw_code} chưa có trong danh mục của tôi.',
                'intent': 'place_not_found',
                'score': score,
                'action': None,
                'target': None,
                'category': None,
                'selection_policy': None,
                'slots': {'attempted': target_info.get('key')},
                'is_valid_target': False
            }

        # Đích là danh mục nhiều điểm (ví dụ toilet)
        if target_info['type'] == 'category':
            cat_key = target_info['key']
            cat_obj = self.categories.get(cat_key, {})
            slots['category'] = cat_key
            cat_name = cat_obj.get('name', 'địa điểm')
            if not bool(cat_obj.get('enabled', True)):
                return {
                    'raw': raw,
                    'text': f'Nhóm địa điểm {cat_name} hiện đang tạm khóa.',
                    'intent': 'category_disabled',
                    'score': score,
                    'action': None,
                    'target': None,
                    'category': cat_key,
                    'selection_policy': None,
                    'slots': slots,
                    'is_valid_target': False
                }
            raw_policy = cat_obj.get('policy')
            if raw_policy is None:
                policy = 'shortest_path'
            elif isinstance(raw_policy, str):
                policy = raw_policy.strip()
            else:
                policy = ''
            if policy not in SUPPORTED_CATEGORY_POLICIES:
                slots['policy'] = raw_policy
                return {
                    'raw': raw,
                    'text': f'Chính sách chọn điểm "{raw_policy}" của nhóm {cat_name} hiện chưa được hỗ trợ.',
                    'intent': 'unsupported_category_policy',
                    'score': score,
                    'action': None,
                    'target': None,
                    'category': cat_key,
                    'selection_policy': None,
                    'slots': slots,
                    'is_valid_target': False
                }
            resp = f'Tôi sẽ tìm đường tới {cat_name} phù hợp nhất cho bạn.' if action != 'replace' else f'Đã đổi lộ trình, tôi sẽ tìm đường tới {cat_name} phù hợp nhất cho bạn.'
            return {
                'raw': raw,
                'text': resp,
                'intent': intent_name,
                'score': score,
                'action': action,
                'target': None,
                'category': cat_key,
                'selection_policy': policy,
                'slots': slots,
                'is_valid_target': True
            }

        # Đích là một địa điểm cụ thể
        target_key = target_info['key']
        place = self.places.get(target_key, {})
        place_name = place.get('name', target_key)
        slots['place_key'] = target_key
        if 'gate_code' in target_info:
            slots['gate'] = target_info['gate_code']

        resp = f'Tôi sẽ dẫn bạn đến {place_name}.' if action != 'replace' else f'Đã đổi lộ trình, tôi sẽ dẫn bạn đến {place_name}.'
        return {
            'raw': raw,
            'text': resp,
            'intent': intent_name,
            'score': score,
            'action': action,
            'target': target_key,
            'category': place.get('category'),
            'selection_policy': 'direct',
            'slots': slots,
            'is_valid_target': True
        }
