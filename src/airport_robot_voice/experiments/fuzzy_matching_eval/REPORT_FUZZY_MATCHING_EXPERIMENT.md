# Báo cáo Thí nghiệm Đối chứng Cơ chế So khớp Gần đúng `difflib.SequenceMatcher` trong NLU (`airport_robot_voice`)

- **Commit nền kiểm chứng:** `5f8910ad8420d0fae86755d9e80d7c8e4749bf52` (nhánh `master`, `nlu.py` giữ nguyên không chỉnh sửa).
- **Môi trường thực thi:** Python 3.12 trong Dev Container ROS 2 Jazzy (`/home/ws`), kiểm thử văn bản offline thuần túy (không khởi chạy Nav2, không phát lệnh chuyển động, kiểm thử phần cứng thật: **`NOT RUN`**).
- **Các tệp tái lập thí nghiệm:**
  - Bộ sinh & kiểm chứng dữ liệu: `build_dataset.py`
  - Bộ dữ liệu có nhãn (400 câu): `dataset.json`
  - Script benchmark 61 cấu hình (kế thừa `NluEngine`): `run_benchmark.py`
  - Bảng CSV 61 cấu hình: `results_61_configs.csv`
  - Số liệu chi tiết & danh sách lỗi: `summary.json`
  - Biểu đồ ảnh hưởng tham số: `plot_parameter_effects.png`

---

## 1. Kiểm tra hiện trạng & cơ sở toán học của `_in_vocab()`

Trong `src/airport_robot_voice/airport_robot_voice/nlu.py` (dòng 257–267), hàm `_in_vocab(self, word, vocab)` thực hiện so khớp gần đúng như sau:
1. Nếu `word in vocab` $\rightarrow$ trả `True` ngay (so khớp chính xác).
2. Nếu `len(word) < 5` $\rightarrow$ trả `False` (`min_len = 5`).
3. Duyệt từng từ `v` trong `vocab`: bỏ qua nếu `len(v) < 5` hoặc `abs(len(v) - len(word)) > 2` (`max_len_diff = 2`).
4. Trả `True` nếu `difflib.SequenceMatcher(None, word, v).ratio() >= 0.88` (`sim_threshold = 0.88`).

### Phân bố độ dài từ vựng thực tế của 23 ý định (`intents.json`)
Tổng số từ nội dung duy nhất sau `clean()` và lọc `STOPWORDS` trên toàn bộ 23 ý định là **169 từ**:
- `len = 1`: 3 từ (1.8%) — `o, ê, ô`
- `len = 2`: 29 từ (17.2%) — `15, a1, a3, b1, b2, wc, ...`
- `len = 3`: 60 từ (35.5%) — `dân, huy, atm, sac, tin, ...`
- `len = 4`: 50 từ (29.6%) — `công, quây, dưng, tiêp, wifi, ...`
- **Tổng `len <= 4`: 142 / 169 từ (84.0%)** — hoàn toàn nằm ngoài phạm vi của `SequenceMatcher` khi `min_len = 5`.
- **`len >= 5`: chỉ 27 / 169 từ (16.0%)**, cụ thể:
  - `len = 5` (20 từ): `check, chiêu, chung, claim, court, hello, hương, khoan, ngoai, nhanh, nhiêm, nhiêu, phong, robot, thank, thoai, thông, trang, trinh, đương`
  - `len = 6` (3 từ): `chuyên, thanks, toilet`
  - `len = 7` (1 từ): `baggage`
  - `len = 8` (2 từ): `boarding, restroom`
  - `len = 11` (1 từ): `information`

### Tương tác toán học giữa 3 tham số `(min_len, max_len_diff, sim_threshold)`
Với `SequenceMatcher(None, a, b).ratio() = 2M / (L_1 + L_2)` (trong đó $M \le \min(L_1, L_2)$ là tổng độ dài các khối khớp chung):
1. **Lỗi thay thế 1 ký tự ($L_1 = L_2 = L$, $M = L - 1$):** $\text{ratio} = (L-1)/L$.
   - $L = 5$: `0.800`; $L = 6$: `0.833`; $L = 7$: `0.857`; $L = 8$: `0.875`; $L = 11$: `0.909`.
   - Hệ quả tại `sim_threshold = 0.88`: **không một từ tiếng Việt nào** và chỉ duy nhất **1/169 từ** (`information`, $L=11$) chịu được lỗi thay thế 1 ký tự! Khi hạ ngưỡng xuống `0.85`, mở khóa lỗi thay thế 1 ký tự cho `baggage` ($L=7$, `0.857`), `boarding`/`restroom` ($L=8$, `0.875`), trong khi **vẫn chặn** thay thế 1 ký tự ở $L=5$ (`0.800`) và $L=6$ (`0.833`) — nơi tập trung nhiều cặp từ tiếng Việt khác nghĩa gần giống nhau (`dương/tương/lương ~ đương`, `trông/chống ~ thông`, `khuyên/thuyên ~ chuyên`).
2. **Lỗi thừa hoặc thiếu 1 ký tự ($|L_1 - L_2| = 1$, $M = \min(L_1, L_2) = L$):** $\text{ratio} = 2L / (2L + 1)$.
   - Với $L = 4$ (`4 vs 5`): `8/9 = 0.889`; $L = 5$ (`5 vs 6`): `10/11 = 0.909`; $L = 6$ (`6 vs 7`): `12/13 = 0.923`.
   - Khi `min_len = 5`: chấp nhận lỗi thừa 1 ký tự cho mọi từ `len >= 5`, nhưng **từ chối lỗi thiếu 1 ký tự của từ 5 chữ** (vì `len(word) = 4 < 5`), chỉ nhận lỗi thiếu 1 ký tự của 7 từ có `len >= 6`.
3. **Chênh lệch độ dài $|L_1 - L_2| = 2$ (`max_len_diff = 2`):** $\text{ratio} \le 2L / (2L + 2) = L / (L + 1)$.
   - Tại `sim_threshold = 0.88`, cần $L / (L+1) \ge 0.88 \iff L \ge 7.33 \Rightarrow L \ge 8$ (chỉ 3 từ mượn tiếng Anh: `boarding`, `restroom`, `information`, **0 từ tiếng Việt**).
   - Tại `sim_threshold = 0.85`, cần $L \ge 6$ (chỉ 7 từ). Do đó `max_len_diff = 2` và `3` gần như là **tham số chết** về độ chính xác nhưng vẫn làm tăng số phép so sánh.

---

## 2. Bộ dữ liệu kiểm tra độc lập (400 câu) & tập Faster-Whisper thực tế đã lưu

- **Danh mục dùng để đánh giá:** `config/places_sim.json` (16 địa điểm, 1 nhóm `toilet`, đủ 3 dịch vụ offline để bao phủ trọn vẹn 23 ý định trong `config/intents.json`).
- **Quy mô & phân bố 7 nhóm (0 câu trùng lặp, 16 câu đánh dấu `ambiguous_label=true` có nhiều ý định hợp lệ):**
  - `clean_in_domain`: 100 câu (75 dev / 25 test), phủ đủ 23/23 ý định.
  - `missing_char`: 50 câu (39 dev / 11 test), thiếu 1 ký tự ở cả từ dài `len >= 5` và từ ngắn `len 3–4`.
  - `extra_char`: 50 câu (38 dev / 12 test), thừa 1 ký tự.
  - `wrong_char`: 50 câu (38 dev / 12 test), sai/đảo 1 ký tự.
  - `near_homograph`: 50 câu (36 dev / 14 test), chứa từ tiếng Việt/Anh thật cách 1–2 edit từ `_vocab` nhưng **khác nghĩa** (nhãn `unknown`, `action=None`).
  - `negation_and_control`: 50 câu (36 dev / 14 test), gồm 28 câu đi nhánh `rule_based` (phủ định 5 nhóm hành động, hủy qua quy tắc, đa đích) và 22 câu đi nhánh `scoring` (tạm dừng, tiếp tục, hủy, đổi đích, hỏi trạng thái, thiếu đích, đích không tồn tại).
  - `out_of_scope`: 50 câu (38 dev / 12 test), ngoài phạm vi hỗ trợ (nhãn `unknown`, `action=None`).
- **Tách tập `dev` (300 câu: 280 `scoring` / 20 `rule_based`) và `test` (100 câu: 92 `scoring` / 8 `rule_based`):** cố định `SEED = 42`, gom nguyên tử theo họ câu/từ gốc (`group_id`) xuyên suốt các nhóm `clean`/`missing`/`extra`/`wrong` để **không có hai biến thể của cùng một từ/câu gốc nằm ở hai tập khác nhau** (`dev_groups ∩ test_groups = ∅`).
- **Tập Faster-Whisper thực tế đã lưu trong repository:** Rà soát toàn bộ `ws` chỉ có 4 mẫu transcript thực tế đã lưu trong `src/.agent/airport_robot_voice/evidence/faster_whisper_verification.log` (`L487–L490`: `"Mấy giờ rồi?"` và 3 file WAV nhiễu/nhạc ra lời bài hát). Không tạo dữ liệu giả thay cho Faster-Whisper thật; trên 4 mẫu thực tế này, cả Baseline `(5, 2, 0.88)`, Selected `(5, 1, 0.85)` và `EXACT_ONLY` đều đạt **4/4 chính xác** (`ask_time` + 3 `unknown`, 0 false action).

---

## 3. Định nghĩa các chỉ tiêu đánh giá

Ký hiệu $N$ là tổng số câu trong tập đánh giá (tính riêng cho `ALL` và tập con `scoring_only` gồm các câu thực sự qua `match_intent()`/`_score_one()`):
- **Intent Accuracy (strict / acceptable):** $\frac{\#\{i : \hat{y}_{\text{intent}}^{(i)} = y_{\text{intent}}^{(i)}\}}{N}$ và $\frac{\#\{i : \hat{y}_{\text{intent}}^{(i)} \in Y_{\text{intent}}^{(i)}\}}{N}$ (với các câu được đánh dấu nhiều ý định hợp lệ cùng một hành động/đích).
- **Action Accuracy:** $\frac{\#\{i : \hat{y}_{\text{action}}^{(i)} = y_{\text{action}}^{(i)}\}}{N}$.
- **Target Accuracy:** trên tập $D = \{i : y_{\text{target}}^{(i)} \neq \text{None} \lor y_{\text{category}}^{(i)} \neq \text{None}\}$ ($|D|=118$ trên dev, $|D|=28$ trên test): $\frac{\#\{i \in D : \hat{y}_{\text{target}}^{(i)} = y_{\text{target}}^{(i)} \land \hat{y}_{\text{category}}^{(i)} = y_{\text{category}}^{(i)}\}}{|D|}$.
- **Exact Match Accuracy:** $\frac{\#\{i : \hat{y}_{\text{intent}}^{(i)} \in Y_{\text{intent}}^{(i)} \land \hat{y}_{\text{action}}^{(i)} = y_{\text{action}}^{(i)} \land \hat{y}_{\text{target}}^{(i)} = y_{\text{target}}^{(i)} \land \hat{y}_{\text{category}}^{(i)} = y_{\text{category}}^{(i)}\}}{N}$.
- **False Action Rate (FAR):** trên tập câu không mong đợi phát lệnh $N_{\text{no-act}} = \#\{i : y_{\text{action}}^{(i)} = \text{None}\}$, tỷ lệ $\frac{\#\{i : y_{\text{action}}^{(i)} = \text{None} \land \hat{y}_{\text{action}}^{(i)} \neq \text{None}\}\}}{N_{\text{no-act}}}$; kèm **FA(unk)** tính riêng trên tập câu có nhãn `expected_intent == 'unknown'` (`near_homograph` + `out_of_scope`, 74 câu trên dev, 26 câu trên test) để đo chính xác hành động ngoài ý muốn phát sinh thêm bởi `SequenceMatcher`.
- **Số câu phát sinh hành động sai (`Wrong Actions`):** $\#\{i : \hat{y}_{\text{action}}^{(i)} \neq \text{None} \land (\hat{y}_{\text{action}}^{(i)} \neq y_{\text{action}}^{(i)} \lor \hat{y}_{\text{target}}^{(i)} \neq y_{\text{target}}^{(i)} \lor \hat{y}_{\text{category}}^{(i)} \neq y_{\text{category}}^{(i)})\}$.
- **Số câu `unknown`:** $\#\{i : \hat{y}_{\text{intent}}^{(i)} = \text{'unknown'}\}$.
- **Thời gian xử lý (`Mean / Median / P95`, µs/câu):** đo thuần `engine.process(text)` bằng `time.perf_counter_ns()` qua 3 lượt lặp sau 1 lượt warm-up, loại trừ thời gian đọc JSON và `NluEngine.__init__()`.

---

## 4. Bảng so sánh Cấu hình hiện tại, Cấu hình được lựa chọn và `EXACT_ONLY`

Lựa chọn cấu hình thực hiện **duy nhất trên tập `dev` (300 câu)** theo thứ tự ưu tiên: (1) không làm tăng `FA(unk)` và `FA(no-act)` so với `EXACT_ONLY`, tối thiểu `Wrong Actions`; (2) tối đa `Action Acc`, `Target Acc`, `Exact Match`; (3) tối đa `Intent Acc`; (4) tối thiểu thời gian xử lý. Cấu hình đứng hạng #1 trên `dev` là **`(5, 1, 0.85)`**.

| Tập | Cấu hình | Intent Acc (strict / acc) | Action Acc | Target Acc | Exact Match (ALL) | Exact Match (Scoring) | FAR (non-act & unk) | Wrong Actions | Unknown | Mean / Med / P95 (µs) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| dev (300) | Baseline (`(5, 2, 0.88)`) | 77.33% / 79.00% | 88.33% | 94.92% | 78.67% | 77.14% | 20.29% (25/74 unk) | 30 | 36 | 587.3 / 542.8 / 904.1 |
| dev (300) | Selected (`(5, 1, 0.85)`) | 78.00% / 79.67% | 88.67% | 96.61% | 79.33% | 77.86% | 20.29% (25/74 unk) | 29 | 35 | 570.0 / 491.9 / 902.2 |
| dev (300) | EXACT_ONLY (`EXACT_ONLY`) | 74.33% / 76.33% | 86.67% | 88.98% | 76.00% | 74.29% | 20.29% (25/74 unk) | 32 | 42 | 439.3 / 428.5 / 496.1 |
| test (100) | Baseline (`(5, 2, 0.88)`) | 76.00% / 76.00% | 86.00% | 96.43% | 75.00% | 72.83% | 20.75% (11/26 unk) | 12 | 15 | 602.3 / 559.7 / 999.9 |
| test (100) | Selected (`(5, 1, 0.85)`) | 76.00% / 76.00% | 86.00% | 96.43% | 75.00% | 72.83% | 20.75% (11/26 unk) | 12 | 15 | 610.5 / 598.0 / 986.4 |
| test (100) | EXACT_ONLY (`EXACT_ONLY`) | 66.00% / 66.00% | 83.00% | 78.57% | 65.00% | 61.96% | 20.75% (11/26 unk) | 15 | 22 | 431.6 / 427.9 / 493.9 |

### Phân rã theo từng nhóm câu (`dev` & `test`)

| Tập | Nhóm câu (`bucket`) | Số câu | EXACT_ONLY (Exact / WA) | Baseline `(5,2,0.88)` (Exact / WA) | Selected `(5,1,0.85)` (Exact / WA) |
|---|---|---:|---:|---:|---:|
| dev | `clean_in_domain` | 75 | 100.00% / 0 | 100.00% / 0 | 100.00% / 0 |
| dev | `extra_char` | 38 | 73.68% / 2 | 86.84% / 1 | 86.84% / 1 |
| dev | `missing_char` | 39 | 84.61% / 2 | 92.31% / 1 | 92.31% / 1 |
| dev | `near_homograph` | 36 | 36.11% / 14 | 36.11% / 14 | 36.11% / 14 |
| dev | `negation_and_control` | 36 | 94.44% / 1 | 94.44% / 1 | 94.44% / 1 |
| dev | `out_of_scope` | 38 | 39.47% / 11 | 39.47% / 11 | 39.47% / 11 |
| dev | `wrong_char` | 38 | 78.95% / 2 | 78.95% / 2 | 84.21% / 1 |
| test | `clean_in_domain` | 25 | 92.00% / 1 | 92.00% / 1 | 92.00% / 1 |
| test | `extra_char` | 12 | 58.33% / 1 | 91.67% / 0 | 91.67% / 0 |
| test | `missing_char` | 11 | 54.55% / 1 | 81.82% / 0 | 81.82% / 0 |
| test | `near_homograph` | 14 | 28.57% / 7 | 28.57% / 7 | 28.57% / 7 |
| test | `negation_and_control` | 14 | 100.00% / 0 | 100.00% / 0 | 100.00% / 0 |
| test | `out_of_scope` | 12 | 41.67% / 4 | 41.67% / 4 | 41.67% / 4 |
| test | `wrong_char` | 12 | 50.00% / 1 | 75.00% / 0 | 75.00% / 0 |

---

## 5. Biểu đồ ảnh hưởng của các tham số

![Ảnh hưởng của các tham số SequenceMatcher trong NLU](plot_parameter_effects.png)

Các quy luật rút ra trực tiếp từ 4 biểu đồ trên `dev` (`scoring = 280 câu`):
1. **Panel A & B (`sim_threshold` và `min_len`):**
   - Hạ `min_len` xuống `3` làm tăng vọt hành động sai lên **33 câu** (`FAR = 23.19%`), vi phạm nguyên tắc an toàn.
   - Hạ `min_len` xuống `4` tại `th = 0.85` tuy tăng thêm 4 câu khớp lỗi gõ ngắn (`Wifii`, `Cổngg`, `Tạm biệtt`, `Phòn`) nhưng **làm phát sinh thêm `+1` false action trên nhóm `near_homograph`** (`U285`: `"Tinh thần thoải mái lắm"` $\rightarrow$ `ask_status/status` do `tinh`/`thai` khớp nhầm ở `len=4`), đồng thời **tăng độ trễ gấp 2.2 lần** (`1,253 µs` vs `570 µs`).
   - Tăng ngưỡng lên `0.95` làm gần như mọi cấu hình tụt về đúng bằng `EXACT_ONLY` (`74.29%` trên dev scoring).
   - Điểm cân bằng tối ưu theo tiêu chí an toàn trên `dev` là **`min_len = 5, sim_threshold = 0.85`**.
2. **Panel C (`max_len_diff`):** Tại `sim_threshold = 0.88` (và toàn bộ lưới khảo sát), các cột `max_len_diff = 1, 2, 3` **cao bằng nhau tuyệt đối** ở mọi mức `min_len` — xác nhận thực nghiệm rằng `max_len_diff > 1` không mang lại lợi ích độ chính xác mà chỉ tăng chi phí duyệt vòng lặp.
3. **Panel D (Độ trễ):** Thời gian xử lý tăng nhanh khi giảm `min_len` (`EXACT_ONLY`: `439 µs` $\rightarrow$ `min_len=6`: `456 µs` $\rightarrow$ `min_len=5`: `570 µs` $\rightarrow$ `min_len=4`: `1,253 µs` $\rightarrow$ `min_len=3`: `2,730 µs`, P95 `~4.9 ms`). Với `min_len = 5`, chi phí tăng thêm chỉ `~0.13 ms/câu`, hoàn toàn không đáng kể so với độ trễ STT Faster-Whisper (`~970 ms`).

---

## 6. Bảng kết quả đầy đủ 61 cấu hình (trên tập lựa chọn tham số `dev = 300 câu`, `scoring = 280 câu`)

| ID | Hạng (dev) | Cấu hình `(min_len, max_diff, th)` | Dev ALL Int(acc) | Dev ALL Act | Dev ALL Tgt | Dev ALL Exact | Dev ALL FAR | Dev FA(unk) | Dev WrongAct | Dev Unk | Dev SC Exact | Mean (µs) | Med (µs) | P95 (µs) |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| C01 | #59 | `(3, 1, 0.80)` | 81.67% | 88.67% | 100.00% | 81.33% | 23.19% | 31 | 33 | 25 | 80.00% | 2414.9 | 2262.6 | 4377.9 |
| C02 | #56 | `(3, 1, 0.85)` | 81.33% | 88.67% | 98.31% | 81.00% | 21.74% | 29 | 31 | 30 | 79.64% | 2422.9 | 2263.7 | 4396.4 |
| C03 | #47 | `(3, 1, 0.88)` | 80.33% | 88.67% | 95.76% | 80.00% | 20.29% | 26 | 30 | 34 | 78.57% | 2410.0 | 2254.0 | 4385.8 |
| C04 | #19 | `(3, 1, 0.90)` | 79.00% | 88.33% | 94.92% | 78.67% | 20.29% | 25 | 30 | 36 | 77.14% | 2421.2 | 2285.2 | 4380.4 |
| C05 | #38 | `(3, 1, 0.95)` | 76.33% | 86.67% | 88.98% | 76.00% | 20.29% | 25 | 32 | 42 | 74.29% | 2416.4 | 2278.2 | 4394.1 |
| C06 | #60 | `(3, 2, 0.80)` | 81.67% | 88.67% | 100.00% | 81.33% | 23.19% | 31 | 33 | 25 | 80.00% | 2818.2 | 2730.0 | 5061.3 |
| C07 | #57 | `(3, 2, 0.85)` | 81.33% | 88.67% | 98.31% | 81.00% | 21.74% | 29 | 31 | 30 | 79.64% | 2843.8 | 2764.4 | 5141.4 |
| C08 | #48 | `(3, 2, 0.88)` | 80.33% | 88.67% | 95.76% | 80.00% | 20.29% | 26 | 30 | 34 | 78.57% | 2817.9 | 2733.1 | 5057.0 |
| C09 | #20 | `(3, 2, 0.90)` | 79.00% | 88.33% | 94.92% | 78.67% | 20.29% | 25 | 30 | 36 | 77.14% | 2817.5 | 2737.8 | 5029.4 |
| C10 | #39 | `(3, 2, 0.95)` | 76.33% | 86.67% | 88.98% | 76.00% | 20.29% | 25 | 32 | 42 | 74.29% | 2893.4 | 2768.0 | 5165.3 |
| C11 | #61 | `(3, 3, 0.80)` | 81.67% | 88.67% | 100.00% | 81.33% | 23.19% | 31 | 33 | 25 | 80.00% | 2981.8 | 2889.9 | 5394.3 |
| C12 | #58 | `(3, 3, 0.85)` | 81.33% | 88.67% | 98.31% | 81.00% | 21.74% | 29 | 31 | 30 | 79.64% | 2967.9 | 2890.6 | 5164.6 |
| C13 | #49 | `(3, 3, 0.88)` | 80.33% | 88.67% | 95.76% | 80.00% | 20.29% | 26 | 30 | 34 | 78.57% | 3027.1 | 2936.0 | 5305.1 |
| C14 | #21 | `(3, 3, 0.90)` | 79.00% | 88.33% | 94.92% | 78.67% | 20.29% | 25 | 30 | 36 | 77.14% | 2944.8 | 2872.8 | 5146.3 |
| C15 | #40 | `(3, 3, 0.95)` | 76.33% | 86.67% | 88.98% | 76.00% | 20.29% | 25 | 32 | 42 | 74.29% | 3013.7 | 2956.9 | 5314.6 |
| C16 | #53 | `(4, 1, 0.80)` | 81.33% | 89.00% | 99.15% | 81.00% | 21.74% | 28 | 31 | 28 | 79.64% | 1246.4 | 1169.4 | 2206.1 |
| C17 | #41 | `(4, 1, 0.85)` | 81.00% | 89.00% | 97.46% | 80.67% | 20.29% | 26 | 29 | 33 | 79.29% | 1244.8 | 1167.0 | 2271.9 |
| C18 | #44 | `(4, 1, 0.88)` | 80.33% | 88.67% | 95.76% | 80.00% | 20.29% | 26 | 30 | 34 | 78.57% | 1273.3 | 1187.4 | 2374.5 |
| C19 | #16 | `(4, 1, 0.90)` | 79.00% | 88.33% | 94.92% | 78.67% | 20.29% | 25 | 30 | 36 | 77.14% | 1222.7 | 1158.9 | 2150.4 |
| C20 | #35 | `(4, 1, 0.95)` | 76.33% | 86.67% | 88.98% | 76.00% | 20.29% | 25 | 32 | 42 | 74.29% | 1251.8 | 1176.2 | 2227.7 |
| C21 | #55 | `(4, 2, 0.80)` | 81.33% | 89.00% | 99.15% | 81.00% | 21.74% | 28 | 31 | 28 | 79.64% | 1360.2 | 1368.8 | 2470.9 |
| C22 | #42 | `(4, 2, 0.85)` | 81.00% | 89.00% | 97.46% | 80.67% | 20.29% | 26 | 29 | 33 | 79.29% | 1329.8 | 1337.6 | 2416.8 |
| C23 | #45 | `(4, 2, 0.88)` | 80.33% | 88.67% | 95.76% | 80.00% | 20.29% | 26 | 30 | 34 | 78.57% | 1366.2 | 1357.7 | 2526.8 |
| C24 | #17 | `(4, 2, 0.90)` | 79.00% | 88.33% | 94.92% | 78.67% | 20.29% | 25 | 30 | 36 | 77.14% | 1331.5 | 1336.4 | 2409.0 |
| C25 | #36 | `(4, 2, 0.95)` | 76.33% | 86.67% | 88.98% | 76.00% | 20.29% | 25 | 32 | 42 | 74.29% | 1368.4 | 1351.1 | 2567.7 |
| C26 | #54 | `(4, 3, 0.80)` | 81.33% | 89.00% | 99.15% | 81.00% | 21.74% | 28 | 31 | 28 | 79.64% | 1357.8 | 1397.0 | 2431.7 |
| C27 | #43 | `(4, 3, 0.85)` | 81.00% | 89.00% | 97.46% | 80.67% | 20.29% | 26 | 29 | 33 | 79.29% | 1383.4 | 1422.0 | 2547.0 |
| C28 | #46 | `(4, 3, 0.88)` | 80.33% | 88.67% | 95.76% | 80.00% | 20.29% | 26 | 30 | 34 | 78.57% | 1395.5 | 1424.0 | 2511.5 |
| C29 | #18 | `(4, 3, 0.90)` | 79.00% | 88.33% | 94.92% | 78.67% | 20.29% | 25 | 30 | 36 | 77.14% | 1400.8 | 1431.7 | 2526.8 |
| C30 | #37 | `(4, 3, 0.95)` | 76.33% | 86.67% | 88.98% | 76.00% | 20.29% | 25 | 32 | 42 | 74.29% | 1388.3 | 1409.8 | 2493.9 |
| C31 | #50 | `(5, 1, 0.80)` | 80.00% | 88.67% | 98.31% | 79.67% | 21.74% | 27 | 31 | 30 | 78.21% | 575.1 | 502.2 | 883.5 |
| C32 | #1 | `(5, 1, 0.85)` **(selected)** | 79.67% | 88.67% | 96.61% | 79.33% | 20.29% | 25 | 29 | 35 | 77.86% | 570.0 | 491.9 | 902.2 |
| C33 | #11 | `(5, 1, 0.88)` | 79.00% | 88.33% | 94.92% | 78.67% | 20.29% | 25 | 30 | 36 | 77.14% | 575.5 | 500.7 | 887.2 |
| C34 | #10 | `(5, 1, 0.90)` | 79.00% | 88.33% | 94.92% | 78.67% | 20.29% | 25 | 30 | 36 | 77.14% | 571.6 | 498.9 | 879.6 |
| C35 | #32 | `(5, 1, 0.95)` | 76.33% | 86.67% | 88.98% | 76.00% | 20.29% | 25 | 32 | 42 | 74.29% | 575.9 | 499.5 | 910.0 |
| C36 | #51 | `(5, 2, 0.80)` | 80.00% | 88.67% | 98.31% | 79.67% | 21.74% | 27 | 31 | 30 | 78.21% | 586.1 | 532.5 | 914.0 |
| C37 | #2 | `(5, 2, 0.85)` | 79.67% | 88.67% | 96.61% | 79.33% | 20.29% | 25 | 29 | 35 | 77.86% | 593.2 | 547.4 | 934.5 |
| C38 | #12 | `(5, 2, 0.88)` **(baseline)** | 79.00% | 88.33% | 94.92% | 78.67% | 20.29% | 25 | 30 | 36 | 77.14% | 587.3 | 542.8 | 904.1 |
| C39 | #13 | `(5, 2, 0.90)` | 79.00% | 88.33% | 94.92% | 78.67% | 20.29% | 25 | 30 | 36 | 77.14% | 595.6 | 545.4 | 916.8 |
| C40 | #33 | `(5, 2, 0.95)` | 76.33% | 86.67% | 88.98% | 76.00% | 20.29% | 25 | 32 | 42 | 74.29% | 590.2 | 542.2 | 929.1 |
| C41 | #52 | `(5, 3, 0.80)` | 80.00% | 88.67% | 98.31% | 79.67% | 21.74% | 27 | 31 | 30 | 78.21% | 606.1 | 623.2 | 949.4 |
| C42 | #3 | `(5, 3, 0.85)` | 79.67% | 88.67% | 96.61% | 79.33% | 20.29% | 25 | 29 | 35 | 77.86% | 599.4 | 607.6 | 935.9 |
| C43 | #15 | `(5, 3, 0.88)` | 79.00% | 88.33% | 94.92% | 78.67% | 20.29% | 25 | 30 | 36 | 77.14% | 608.0 | 619.3 | 952.7 |
| C44 | #14 | `(5, 3, 0.90)` | 79.00% | 88.33% | 94.92% | 78.67% | 20.29% | 25 | 30 | 36 | 77.14% | 606.2 | 615.0 | 967.2 |
| C45 | #34 | `(5, 3, 0.95)` | 76.33% | 86.67% | 88.98% | 76.00% | 20.29% | 25 | 32 | 42 | 74.29% | 612.6 | 644.6 | 974.1 |
| C46 | #6 | `(6, 1, 0.80)` | 79.33% | 88.67% | 96.61% | 79.00% | 20.29% | 25 | 29 | 36 | 77.50% | 460.4 | 457.1 | 543.3 |
| C47 | #8 | `(6, 1, 0.85)` | 78.67% | 88.00% | 94.92% | 78.33% | 20.29% | 25 | 29 | 38 | 76.79% | 459.2 | 457.6 | 536.9 |
| C48 | #22 | `(6, 1, 0.88)` | 78.00% | 87.67% | 93.22% | 77.67% | 20.29% | 25 | 30 | 39 | 76.07% | 452.0 | 449.4 | 521.1 |
| C49 | #23 | `(6, 1, 0.90)` | 78.00% | 87.67% | 93.22% | 77.67% | 20.29% | 25 | 30 | 39 | 76.07% | 454.2 | 452.7 | 523.2 |
| C50 | #29 | `(6, 1, 0.95)` | 76.33% | 86.67% | 88.98% | 76.00% | 20.29% | 25 | 32 | 42 | 74.29% | 450.9 | 449.9 | 519.5 |
| C51 | #5 | `(6, 2, 0.80)` | 79.33% | 88.67% | 96.61% | 79.00% | 20.29% | 25 | 29 | 36 | 77.50% | 457.9 | 454.2 | 540.2 |
| C52 | #7 | `(6, 2, 0.85)` | 78.67% | 88.00% | 94.92% | 78.33% | 20.29% | 25 | 29 | 38 | 76.79% | 457.6 | 454.6 | 539.9 |
| C53 | #27 | `(6, 2, 0.88)` | 78.00% | 87.67% | 93.22% | 77.67% | 20.29% | 25 | 30 | 39 | 76.07% | 471.1 | 464.5 | 565.0 |
| C54 | #24 | `(6, 2, 0.90)` | 78.00% | 87.67% | 93.22% | 77.67% | 20.29% | 25 | 30 | 39 | 76.07% | 456.7 | 453.1 | 537.5 |
| C55 | #30 | `(6, 2, 0.95)` | 76.33% | 86.67% | 88.98% | 76.00% | 20.29% | 25 | 32 | 42 | 74.29% | 457.1 | 454.4 | 536.0 |
| C56 | #4 | `(6, 3, 0.80)` | 79.33% | 88.67% | 96.61% | 79.00% | 20.29% | 25 | 29 | 36 | 77.50% | 456.2 | 450.6 | 533.9 |
| C57 | #9 | `(6, 3, 0.85)` | 78.67% | 88.00% | 94.92% | 78.33% | 20.29% | 25 | 29 | 38 | 76.79% | 459.6 | 453.5 | 549.9 |
| C58 | #26 | `(6, 3, 0.88)` | 78.00% | 87.67% | 93.22% | 77.67% | 20.29% | 25 | 30 | 39 | 76.07% | 457.6 | 453.6 | 538.3 |
| C59 | #25 | `(6, 3, 0.90)` | 78.00% | 87.67% | 93.22% | 77.67% | 20.29% | 25 | 30 | 39 | 76.07% | 456.8 | 453.2 | 533.6 |
| C60 | #31 | `(6, 3, 0.95)` | 76.33% | 86.67% | 88.98% | 76.00% | 20.29% | 25 | 32 | 42 | 74.29% | 457.5 | 453.4 | 535.8 |
| C61 | #28 | `EXACT_ONLY` **(exact)** | 76.33% | 86.67% | 88.98% | 76.00% | 20.29% | 25 | 32 | 42 | 74.29% | 439.3 | 428.5 | 496.1 |

---

## 7. Phân tích các trường hợp nhận dạng sai & tác động thực sự của `SequenceMatcher`

1. **Lợi ích thực tế của `SequenceMatcher` so với `EXACT_ONLY`:**
   - Trên `dev`: `(5, 1, 0.85)` sửa đúng **10 câu lỗi ký tự** so với `EXACT_ONLY` (8 câu chung với baseline + 2 câu mới vượt baseline: `U203` `"Khu baggege ở đâu"` và `U229` `"Restrrom ở đâu"`), giảm `Wrong Actions` từ `32` xuống `29` vì ngăn hiện tượng mất từ khóa chính rồi rơi nhầm sang `checkin` qua từ `"khu"`/`"quầy"`.
   - Trên tập `test` độc lập (100 câu, các họ từ chưa từng thấy trong `dev`): cả `(5, 2, 0.88)` và `(5, 1, 0.85)` đều nâng Exact Match từ **`65.00%` $\rightarrow$ `75.00%` (`+10.00%`)**, nâng Target Accuracy từ **`78.57%` $\rightarrow$ `96.43%` (`+17.86%`)**, và giảm `Wrong Actions` từ **`15` $\rightarrow$ `12` (`-3`)** (cứu các câu như `"Quầy informaton ở đâu"`, `"Quầy informationn ở đâu"`, `"Quầy informasion đâu"`, `"Thnks bạn nhé"`, `"Thanka bạn nhé"`, `"Helloo bạn ơi"`, `"Khoann chút đã"`), trong khi **không phát sinh thêm bất kỳ false action nào** (`FA(unk)` giữ nguyên `11/26` như `EXACT_ONLY`).
2. **Vì sao `FAR` nền ở mức ~20% trên cả `EXACT_ONLY` lẫn cấu hình có `SequenceMatcher`?**
   - **Phát hiện quan trọng:** 100% số câu false action nền trên `near_homograph` và `out_of_scope` (`25/74` trên `dev`, `11/26` trên `test`) xuất hiện **ngay cả khi tắt hoàn toàn `SequenceMatcher` (`EXACT_ONLY`)**. Nguyên nhân là cơ chế so khớp túi từ (bag-of-words exact match) tại ngưỡng `35.0` và cụm boost từ đơn:
     - Từ đồng âm/trùng sau bỏ dấu thanh: `"Huy hiệu này đẹp thật đấy"` khớp boost từ đơn `"huy"` của `cancel_robot` (`95.0`); `"Kể cho tôi một câu chuyện cười đi"` khớp `"chuyên"` của `cancel_robot` (`46.1`).
     - Trùng từ đơn ngoài miền với danh mục sân bay: `"Chính sách hoàn vé thế nào"` / `"Có khu vui chơi cho trẻ em không"` / `"Hãng hàng không nào ít bị hoãn nhất"` khớp `"ve"`, `"khu"`, `"hang"` của `ask_checkin` (`46–50`); `"Thủ đô của nước Pháp là gì"` khớp `"nươc"` của `ask_food` (`59.4`); `"Chứng khoán hôm nay tăng hay giảm"` khớp `"khoan"` của `pause_robot` (`46.6`).
     - Câu lỗi ký tự mất từ phân biệt: `"Tạm biệ bạn nhé"` mất `"biêt"` nên còn từ `"tam"` khớp `pause_robot` (`75.5`).
   - Điều này chứng minh `SequenceMatcher` với `min_len = 5, max_len_diff = 1, sim_threshold = 0.85` **không phải nguồn gây false action** — muốn giảm `FAR` nền cho câu ngoài phạm vi cần cải tiến tầng scoring/ngưỡng/từ đơn trong `intents.json` (ngoài phạm vi thí nghiệm này).
3. **Bằng chứng không nên hạ `min_len` xuống 3 hoặc 4:**
   - Tại `(4, 1, 0.85)`: `"Tinh thần thoải mái lắm"` (`U285`) bị nhảy từ `ask_charging/None` sang `ask_status/status` (`+1` false action mới).
   - Tại `(3, 1, 0.80)`: phát sinh thêm `+4` false action (`Wrong Actions = 33`, `FAR = 23.19%`) và P95 tăng gần `5 ms`.

---

## 8. Các giới hạn của thí nghiệm

1. **Dữ liệu lỗi gõ/nhiễu là tập tổng hợp có kiểm soát:** 150 câu lỗi thiếu/thừa/sai ký tự được thiết kế thủ công để bao phủ đồng đều các độ dài từ, không phản ánh chính xác phân bố lỗi âm vị thực tế của Faster-Whisper tiếng Việt (vốn chủ yếu nhầm âm tiết tiếng Việt hoàn chỉnh hơn là mất/thừa 1 ký tự trong từ).
2. **Dữ liệu Faster-Whisper thật lưu trong repo còn rất ít (4 mẫu):** Chưa đủ cỡ mẫu để kết luận thống kê trên giọng nói thật; cần thu thêm tối thiểu 50–100 câu ghi âm thực tế từ micro ThinkPad trong môi trường ồn phòng lab/hành lang.
3. **Tập `test` gồm 100 câu (nhóm theo họ từ):** Việc gom nguyên tử theo họ từ chống rò rỉ dữ liệu triệt để, nhưng khiến các từ dài (`information`, `thanks`, `hello`, `khoan`) tập trung một phần vào `test`, nên mức tăng tuyệt đối `+10%` trên `test` phản ánh nhóm từ mượn/từ dài nhiều hơn trung bình tiếng Việt thuần.
4. **Đánh giá trên một danh mục (`places_sim.json`):** Kết quả `_in_vocab()` chỉ phụ thuộc `intents.json` (không phụ thuộc danh mục), nhưng Target Accuracy đo trên `places_sim.json`.

---

## 9. Đề xuất tham số cuối cùng & cách trình bày trong báo cáo Đồ án II

### Đề xuất tham số cuối cùng
- **Có nên giữ `SequenceMatcher` không?** **CÓ — nên giữ**, nhưng dùng cấu hình tinh gọn hơn. Trên tập đánh giá độc lập, `SequenceMatcher` cải thiện rõ rệt khả năng chống lỗi ký tự ở nhóm từ khóa dài (`+10.0%` Exact Match, `+17.9%` Target Accuracy trên `test`; giảm `Wrong Actions` ở cả `dev` lẫn `test`) với chi phí độ trễ chỉ `~0.14–0.18 ms/câu` và **0 false action phát sinh thêm** khi `min_len = 5`.
- **Đề xuất chọn `(min_len=5, max_len_diff=1, sim_threshold=0.85)`** (thay cho `(5, 2, 0.88)` hiện tại) — hoặc giữ `(5, 2, 0.88)` nếu ưu tiên không đổi mã nguồn sản phẩm:
  - **`min_len = 5`:** giữ nguyên (được chứng minh chặt chẽ: `<= 4` làm tăng false action trên `near_homograph` và tăng gấp 2–5 lần độ trễ; `>= 6` bỏ lỡ các từ 5 ký tự tiếng Việt).
  - **`max_len_diff = 1`:** rút gọn từ `2` xuống `1` (chứng minh cả toán học lẫn thực nghiệm 61 cấu hình rằng `diff >= 2` có **0% cải thiện độ chính xác** trên từ vựng NLU hiện tại nhưng vẫn tốn phép so sánh).
  - **`sim_threshold = 0.85`:** điều chỉnh nhẹ từ `0.88` xuống `0.85` giúp mở khóa sửa lỗi thay thế 1 ký tự cho từ 7–8 ký tự (`baggage`, `boarding`, `restroom`), tăng Exact Match trên `dev` (`78.67% -> 79.33%`), giảm `Wrong Actions` (`30 -> 29`), giữ nguyên `0` false action tăng thêm trên `dev` và giữ nguyên `75.00%` Exact Match / `12` Wrong Actions trên `test`.
  - *(Lưu ý: chưa sửa `nlu.py`; chờ bạn đánh giá và xác nhận có muốn áp dụng `(5, 1, 0.85)` vào `nlu.py` hay giữ nguyên `(5, 2, 0.88)`.)*

### Đề xuất cách trình bày trong báo cáo Đồ án II
1. **Mục thiết kế NLU:** Trình bày ngắn gọn công thức `ratio = 2M / (L_1 + L_2)` cùng thống kê phân bố độ dài 169 từ vựng (`84%` có `len <= 4`, `16%` có `len >= 5`) để giải thích vì sao cần rào `min_len = 5` cho tiếng Việt đơn âm tiết.
2. **Mục thực nghiệm tham số:** Đặt **1 bảng tóm tắt so sánh 4 cấu hình đại diện** (`EXACT_ONLY`, `(3, 1, 0.80)` minh họa rủi ro quá lỏng, Baseline `(5, 2, 0.88)`, Đề xuất `(5, 1, 0.85)`) trên cả `dev` và `test`, kèm **hình 4 biểu đồ `plot_parameter_effects.png`**; đưa bảng đầy đủ 61 cấu hình vào **Phụ lục**.
3. **Mục bàn luận & hạn chế:** Nêu thẳng 2 điểm tạo độ tin cậy học thuật cao: (i) `SequenceMatcher` chủ yếu phát huy tác dụng trên từ mượn/từ dài (`>= 5` ký tự) và không làm tăng false action khi `min_len = 5`; (ii) nguồn false action chính trên câu ngoài phạm vi đến từ khớp túi từ chính xác ở ngưỡng `35.0` — mở ra hướng cải tiến xác thực ngoài phạm vi (OOS rejection) ở giai đoạn sau.
