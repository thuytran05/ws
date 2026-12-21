# Báo cáo Khảo sát Thực nghiệm Công thức Tính điểm, Ngưỡng và Priority trong NLU (Giai đoạn 2)

- **Ngày lập báo cáo:** 2026-12-22
- **Commit nền:** `19477de2d6fce70ba0415f742066b990c23a95aa` + thay đổi Giai đoạn 1 (đã loại bỏ `difflib.SequenceMatcher`, chỉ so khớp chính xác sau chuẩn hóa tiếng Việt)
- **Trạng thái áp dụng vào mã nguồn sản phẩm:** **CHƯA ÁP DỤNG** (đang chờ người dùng phê duyệt kết quả khảo sát trước khi chỉnh `nlu.py` / `intents.json`)
- **Phân loại bằng chứng:**
  - Bộ dữ liệu chính (`dev`/`test`) và bộ bản đồ thật `22_10_c7`: **Thực nghiệm văn bản offline** (không chạy qua micro/STT thật, không có chuyển động robot thật).
  - Bộ mẫu Faster-Whisper (`4` câu): **Dữ liệu transcript nhận dạng giọng nói thực tế đã lưu** từ `faster_whisper_verification.log:L487-L490`, đánh giá offline qua NLU.

---

## 1. Mục tiêu và Phân tích Nguyên nhân Gốc của Cấu hình Hiện tại

Cấu hình sản phẩm hiện tại (`B(90,5)_th35_pm10`) sau Giai đoạn 1 (loại bỏ `SequenceMatcher`) sử dụng:

- Công thức cộng điểm cụm ưu tiên: $S_{\text{new}} = \max(S_{\text{base}}, 90) + 5L$ (với $L$ là số từ của cụm ưu tiên dài nhất khớp).
- Ngưỡng chấp nhận ý định: $\text{threshold} = 35$.
- Cơ chế ưu tiên: bật `priority` (`1, 2, 3`) trong khoảng biên `priority_margin = 10`.

### 1.1. Phân tích nguyên nhân 3 câu ngoài phạm vi (OOS) bị hiểu nhầm

| Câu đầu vào | Chuẩn hóa | Từ nội dung | Kết quả hiện tại (`B(90,5)_th35_pm10`) | Nguyên nhân gốc (`CONFIRMED`) |
|---|---|---|---|---|
| `"Huy hiệu này đẹp thật đấy"` | `huy hiêu nay đep thật đây` | `['huy', 'hiêu', 'nay', 'đep', 'thât', 'đây']` | `cancel_robot` (`action='cancel'`, `score=95.0`) | Từ đơn `"huy"` nằm trong `boost` của `cancel_robot` ($L=1$). Dù $S_{\text{base}} = 53.7$, hàm sàn $\max(S_{\text{base}}, 90) + 5\cdot 1 = 95.0$ nhảy vọt vượt mọi ngưỡng hợp lý. |
| `"Kể cho tôi một câu chuyện cười đi"` | `kê cho tôi môt câu chuyên cươi đi` | `['kê', 'môt', 'câu', 'chuyên', 'cươi']` | `cancel_robot` (`action='cancel'`, `score=46.1`) | Từ `"chuyện"` bỏ dấu thanh thành `"chuyên"`, trùng với `"chuyến"` trong `cancel_robot` (`hủy chuyến`). $S_{\text{base}} = 46.13 \ge 35.0$ nên vượt ngưỡng thấp `35`. |
| `"Khách sạn nào gần đây giá rẻ"` | `khach san nao gân đây gia re` | `['khach', 'san', 'gân', 'đây', 'gia', 're']` | `place_not_found` (qua `ask_toilet`, `score=46.6`) | Từ `"gần"` $\to$ `"gân"` ($df=1$, $\text{IDF}=3.485$) trùng với `ask_toilet` (`nhà vệ sinh gần nhất`). $S_{\text{base}} = 46.56 \ge 35.0$ nên bị đẩy sang nhánh hỏi vị trí. |

Hai lỗi hệ thống nổi bật ở cấu hình hiện tại:
1. **Ngưỡng `35` quá thấp** khiến câu OOS chỉ trùng 1 từ có IDF cao đạt `40–65` điểm và kích hoạt hành động giả (`FAR_OOS = 38.78%` trên `dev`, `33.33%` trên `test`, `43.75%` trên tập `22_10_c7`).
2. **Hàm sàn $\max(S_{\text{base}}, 90)$** phá vỡ quan hệ tỷ lệ với $S_{\text{base}}$: bất kỳ cụm ưu tiên đơn từ nào ($L=1$, như `"huy"`) dù $S_{\text{base}}$ thấp vẫn lập tức nhảy lên `95.0`.

---

## 2. Thiết kế Thí nghiệm và Bộ dữ liệu Đánh giá

- **Script sinh dữ liệu:** `build_scoring_dataset.py` (`SEED = 2026`, không rò rỉ biến thể cùng nhóm giữa `dev` và `test`).
- **Tập chính (`dataset_voice_23intents.json`, dùng `places_sim.json`):** `364` câu tiếng Việt duy nhất, phủ đủ **23/23 ý định**:
  - Tập lựa chọn tham số **`dev`**: `254` câu (`227` nhánh `scoring`, `27` nhánh `rule_based`; `156` câu hợp lệ + `98` câu OOS/dễ nhầm).
  - Tập đánh giá độc lập **`test`**: `110` câu (`97` nhánh `scoring`, `13` nhánh `rule_based`; `68` câu hợp lệ + `42` câu OOS/dễ nhầm).
- **Tập kiểm tra chức năng bản đồ `22_10_c7` (`dataset_real_22_10_c7.json`, dùng `places.json` — 6 địa điểm: `info_desk`, `checkin`, `gate_b1`, `gate_b2`, `gate_b3`, `toilet_1`):** `80` câu văn bản tự xây dựng (`68` `scoring`, `12` `rule_based`; **lưu ý:** có **`19` câu trùng sau chuẩn hóa** với `dataset_voice_23intents.json` — `11` câu trùng `dev`, `8` câu trùng `test` — nên **không coi là tập độc lập** và **không phải tập dữ liệu giọng nói thực tế**).
- **Tập đánh giá độc lập mới (`dataset_independent_v2.json`, dùng `places.json` — `22_10_c7`):** `120` câu văn bản tự xây dựng theo `7` họ câu, đã kiểm chứng **`0` câu trùng sau chuẩn hóa** với cả `dataset_voice_23intents.json` (`364` câu) lẫn `dataset_real_22_10_c7.json` (`80` câu); chỉ chạy đánh giá một lần duy nhất trên `NluEngine` sản phẩm sau khi hoàn tất chỉnh sửa (không dùng để dò tham số).
- **Tập Faster-Whisper đã lưu:** `4` câu thực tế từ `faster_whisper_verification.log:L487-L490`.
- **Không gian khảo sát (chỉ chọn tham số trên `dev`):**
  - Giai đoạn 1 (`160` cấu hình): 4 họ công thức **A** ($S_{\text{base}}$), **B** ($\max(S_{\text{base}}, B) + \alpha L$, $B \in \{60,70,80,90\}$, $\alpha \in \{0,3,5,10\}$), **C** ($S_{\text{base}} + \alpha L$, $\alpha \in \{5,10,15,20\}$), **D** ($S_{\text{base}} + \alpha \max(0, L-1)$, $\alpha \in \{5,10,15,20\}$) $\times$ `10` ngưỡng (`25, 30, 35, 40, 45, 50, 55, 60, 70, 80`), giữ `priority=True, margin=10`.
  - Giai đoạn 2 (`30` cấu hình): khảo sát `priority=False` và `priority=True` với `margin in [0, 5, 10, 15]` trên các ứng viên tốt nhất mỗi họ.

---

## 3. Kết quả Khảo sát và Biên Pareto (Stage 1 & Stage 2)

Biểu đồ tổng hợp được lưu tại `plot_scoring_survey.png`; bảng đầy đủ nằm trong `stage1_formula_threshold.csv` (`160` dòng) và `stage2_priority_ablation.csv` (`30` dòng).

### 3.1. So sánh các Cấu hình Đại diện trên `dev`, `test` và `real_22_10_c7`

> Lưu ý tách bạch hành động: `wm` = số câu sinh **hành động chuyển động sai** (`navigate`, `replace`, `pause`, `resume`, `cancel`); `wi` = số câu sinh **hành động thông tin sai** (`help`, `status`); `FAR_OOS` = tỷ lệ câu ngoài phạm vi nhưng vẫn phát sinh hành động bất kỳ.

| Cấu hình | DEV Exact (`254`) | DEV Valid (`156`) | DEV OOS Rej (`98`) | DEV FAR_OOS | DEV `wm` | TEST Exact (`110`) | TEST Valid (`68`) | TEST FAR_OOS | TEST `wm` | REAL `22_10_c7` Exact (`80`) | REAL Valid (`64`) | REAL FAR_OOS | REAL `wm` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`B(90,5)_th35_pm10` (Hiện tại)** | 75.20% | 97.44% | 39.80% | **38.78%** | **34** | 74.55% | 97.06% | **33.33%** | **13** | 87.50% | 100.00% | **43.75%** | **6** |
| `A(0,0)_th60_pm10` (Không boost) | 91.34% | 89.74% | 93.88% | 4.08% | 6 | 89.09% | 85.29% | 0.00% | 1 | 90.00% | 90.62% | 6.25% | 1 |
| `A(0,0)_th70_pm10` (Không boost) | 90.16% | 85.26% | 97.96% | 2.04% | 4 | 89.09% | 82.35% | 0.00% | 1 | 85.00% | 82.81% | 6.25% | 1 |
| `D(0,15)_th60_pm10` ($L\ge 2$) | 94.49% | 95.51% | 92.86% | 4.08% | 6 | 97.27% | 98.53% | 0.00% | 0 | 95.00% | 96.88% | 6.25% | 1 |
| `D(0,20)_th70_pm10` ($L\ge 2$) | 95.67% | 94.87% | 96.94% | 2.04% | 4 | 96.36% | 94.12% | 0.00% | 0 | 92.50% | 92.19% | 6.25% | 1 |
| **`B(90,5)_th70_pm10` (Chỉ nâng ngưỡng)** | **96.85%** | **97.44%** | 95.92% | 3.06% | 4 | 94.55% | 94.12% | 0.00% | 0 | **96.25%** | **98.44%** | 12.50% | 2 |
| **`C(0,15)_th70_pm10` (Khuyến nghị cân bằng)** | **96.06%** | **95.51%** | **96.94%** | **2.04%** | **4** | **95.45%** | **95.59%** | **0.00%** | **0** | **95.00%** | **95.31%** | **6.25%** | **1** |
| **`C(0,20)_th80_pm10` (Siết an toàn tối đa)** | 94.49% | 91.67% | **98.98%** | **0.00%** | **2** | 95.45% | 95.59% | **0.00%** | **0** | 95.00% | 93.75% | **0.00%** | **0** |

### 3.2. Kiểm tra trực tiếp 3 câu OOS ví dụ và 4 mẫu Faster-Whisper thực tế

| Cấu hình | `"Huy hiệu này đẹp thật đấy"` | `"Kể cho tôi một câu chuyện cười đi"` | `"Khách sạn nào gần đây giá rẻ"` | 4 mẫu Faster-Whisper (`faster_whisper_verification.log`) |
|---|---|---|---|---|
| `B(90,5)_th35_pm10` (Hiện tại) | `cancel_robot` (`cancel`, **95.0**) ❌ | `cancel_robot` (`cancel`, **46.1**) ❌ | `place_not_found` (**46.6**) ❌ | **4/4 đúng** (`ask_time` 110.0; 3 OOS $\le$ 24.4) |
| `B(90,5)_th70_pm10` | `cancel_robot` (`cancel`, **95.0**) ❌ | `unknown` (46.1) ✅ | `unknown` (46.6) ✅ | **4/4 đúng** |
| **`C(0,15)_th70_pm10`** | **`unknown` (68.7) ✅** | **`unknown` (46.1) ✅** | **`unknown` (46.6) ✅** | **4/4 đúng** (`ask_time` 130.0; 3 OOS $\le$ 24.4) |
| **`C(0,20)_th80_pm10`** | **`unknown` (73.7) ✅** | **`unknown` (46.1) ✅** | **`unknown` (46.6) ✅** | **4/4 đúng** (`ask_time` 140.0; 3 OOS $\le$ 24.4) |

### 3.3. Phân tích Vai trò của Từng Thành phần

1. **Họ công thức A (`S_base` thuần, không boost):** Giảm mạnh độ chính xác câu hợp lệ (`valid = 82.8%–90.6%`), đặc biệt ở các câu nói tự nhiên có cụm cố định ngắn (`"Đi cùng tôi tới..."`, `"Chúng ta đã tới chưa"`, `"Đang đi đâu đấy"`). Kết luận: **cụm ưu tiên có giá trị thực nghiệm rõ rệt**, không nên bỏ hoàn toàn.
2. **Họ công thức B ($\max(S_{\text{base}}, B) + \alpha L$):** Nếu chỉ tăng ngưỡng từ `35` lên `70` (`B(90,5)_th70_pm10`), điểm Exact cao nhất (`96.85%` dev, `96.25%` real), nhưng **không khắc phục được bẫy sàn `90`** ở cụm đơn từ (`"Huy hiệu này đẹp thật đấy"` vẫn nhảy lên `95.0` và phát `cancel`).
3. **Họ công thức C ($S_{\text{base}} + \alpha L$):** Loại bỏ hoàn toàn hàm sàn `max(S_base, 90)`, giữ tính tuyến tính theo $S_{\text{base}}$. Với $\alpha = 15, \text{threshold} = 70$:
   - Giảm `FAR_OOS` từ `38.78%` xuống **`2.04%`** trên `dev`, từ `33.33%` xuống **`0.00%`** trên `test` (`0` hành động chuyển động sai), và từ `43.75%` xuống **`6.25%`** trên `22_10_c7` (`1` câu `"Chính sách hoàn vé máy bay thế nào"` do trùng `"vé máy bay"`).
   - Giữ `valid` ở mức cao **`95.3%–95.6%`** đồng đều trên cả 3 tập; giải quyết dứt điểm cả 3 câu OOS minh họa.
   - Đánh đổi minh bạch: trên tập `22_10_c7`, có 3 câu ngắn/ít từ trùng từ vựng bị từ chối thành `unknown` (`"Cổng B3 nằm ở đâu"` `60.6`, `"Đưa tôi tới bàn thông tin"` `63.3`, `"Bạn làm được gì"` `45.0`). Nếu tăng ngưỡng lên `80` (`C(0,20)_th80_pm10`), `FAR_OOS` đạt **`0.00%`** cả 3 tập nhưng mất thêm câu hợp lệ quan trọng `"Tôi muốn đến cổng B3"` (`75.5 < 80`) và 3 câu `place_not_found` (`75.5 < 80`).
4. **Họ công thức D ($S_{\text{base}} + \alpha \max(0, L-1)$):** Chặn triệt để mọi cụm ưu tiên 1 từ, nhưng làm tụt điểm của các lệnh đơn từ hợp lệ như `"Hủy luôn đi robot"` (`62.4 < 70`) và `"Đổi sang cổng B2"` (`68.4 < 70`) vì `"huy"` và `"doi"` có $L=1$.
5. **Cơ chế `priority` và `priority_margin`:**
   - Tại ngưỡng thấp `35` (cũ), `priority` làm tăng hành động sai (`FAR_OOS` tăng từ `34.69%` lên `38.78%` trên `dev`) vì nó cho phép ý định hành động ưu tiên cao (`priority=3`, như `cancel_robot`) thắng các ý định không hành động có điểm thấp tương đương.
   - Khi nâng ngưỡng lên `70` (`C(0,15)_th70`), `priority` với `priority_margin = 10` không còn khuếch đại nhiễu OOS (cùng `dev = 96.06%`, `test = 95.45%` như `noprio`) và **cải thiện tập bản đồ thật `22_10_c7` từ `93.75%` lên `95.00%`** (giải quyết đúng ca điểm sát nhau giữa `guide_me` ưu tiên 3 và ý định khác).

---

## 4. Phân tích Đầy đủ 23 Ý định cho Câu `"Dẫn tôi đến cổng B1"` trên Bản đồ Thật (`places.json` — `22_10_c7`)

- **Đầu vào gốc:** `"Dẫn tôi đến cổng B1"`
- **Chuẩn hóa thống nhất:** `"dân tôi đên công b1"`
- **Từ nội dung sau lọc stopwords:** `['dân', 'công', 'b1']` (đã loại `'tôi'`, `'đên'`)
- **Trích xuất đích trên `places.json`:** `place_key = 'gate_b1'`, `gate = 'B1'`, `category = 'gate'`, `is_valid_target = True`
- **Bảng DF / IDF ($N = 23$ ý định, $\text{IDF}(w) = \ln((N+1)/(df+1)) + 1$):**
  - `'dân'`: $df = 5$, $\text{IDF} = 2.386294$ (thuộc `capability`, `ask_checkin`, `guide_me`, `cancel_robot`, `ask_status`)
  - `'công'`: $df = 2$, $\text{IDF} = 3.079442$ (thuộc `ask_gate_location`, `guide_me`)
  - `'b1'`: $df = 1$, $\text{IDF} = 3.484907$ (thuộc `guide_me`)
  - Tổng trọng số mẫu số: $W_{\text{total}} = 8.950643$.

| # | Ý định | Priority | Action | Từ khớp | $S_{\text{base}}$ | Cụm boost khớp ($L$) | `B(90,5)_th35` | `C(0,15)_th70` |
|---:|---|---:|---|---|---:|---|---:|---:|
| 1 | `guide_me` | 3 | `navigate` | `dân, công, b1` | **100.00** | `dân tôi`, `dân tôi đên` ($L=3$) | **115.00** | **145.00** |
| 2 | `ask_gate_location` | 2 | `navigate` | `công` | 34.40 | — | 34.40 | 34.40 |
| 3 | `capability` | 1 | `help` | `dân` | 26.66 | — | 26.66 | 26.66 |
| 4 | `ask_checkin` | 2 | `navigate` | `dân` | 26.66 | — | 26.66 | 26.66 |
| 5 | `cancel_robot` | 3 | `cancel` | `dân` | 26.66 | — | 26.66 | 26.66 |
| 6 | `ask_status` | 3 | `status` | `dân` | 26.66 | — | 26.66 | 26.66 |
| 7–23 | 17 ý định còn lại (`greeting`, `thanks`, `goodbye`, `ask_toilet`, `ask_food`, `ask_baggage`, `ask_info_desk`, `ask_atm`, `ask_security`, `pause_robot`, `resume_robot`, `replace_target`, `go_home`, `ask_wifi`, `ask_charging`, `ask_hours`, `ask_time`) | 1–3 | tương ứng | — | 0.00 | — | 0.00 | 0.00 |

- **Kết quả cuối:** `intent = 'guide_me'`, `action = 'navigate'`, `target = 'gate_b1'`, `text = "Tôi sẽ dẫn bạn đến cổng B1."` (giống nhau ở cả cấu hình hiện tại và cấu hình đề xuất).

---

## 5. Khuyến nghị Chờ Phê duyệt và Giới hạn Thí nghiệm

### 5.1. Đề xuất trình người dùng phê duyệt (CHƯA áp dụng vào `nlu.py`)

- **Phương án khuyến nghị chính — `C(0,15)_th70_pm10`:**
  - Công thức: $S_{\text{new}} = S_{\text{base}} + 15L$ (loại bỏ sàn `max(S_base, 90)`).
  - Ngưỡng chấp nhận: `threshold = 70.0`.
  - Cơ chế ưu tiên: giữ `use_priority = True`, `priority_margin = 10.0`.
  - Lý do: cân bằng tốt nhất giữa an toàn OOS (`FAR_OOS`: `38.78% → 2.04%` trên `dev`, `33.33% → 0.00%` trên `test`, `43.75% → 6.25%` trên `22_10_c7`, xử lý đúng cả 3 câu OOS ví dụ) và độ phủ câu hợp lệ (`valid = 95.3%–95.6%` đều trên cả 3 tập).
- **Hai phương án biên để người dùng cân nhắc thay thế nếu muốn ưu tiên cực đoan hơn:**
  - Nếu muốn **an toàn OOS tuyệt đối (`0.00%` trên cả 3 tập)** và chấp nhận hành khách cần nói rõ hơn ở câu ngắn: **`C(0,20)_th80_pm10`** (`valid = 91.67%` dev, `93.75%` real).
  - Nếu muốn **thay đổi ít nhất (`valid = 97.44%` dev, `98.44%` real)** và chấp nhận giữ sàn `90`: **`B(90,5)_th70_pm10`** (chỉ đổi `threshold: 35 → 70`, nhưng câu `"Huy hiệu này đẹp thật đấy"` vẫn phát `cancel`).

### 5.2. Giới hạn của thí nghiệm
- Tập `364` câu và `80` câu là dữ liệu văn bản offline tự biên soạn theo phân bố giọng nói thực tế; tập Faster-Whisper thực tế hiện mới có `4` mẫu đã lưu trong repo.
- Độ trễ trung bình xử lý NLU đo được là ~`0.40–0.44 ms/câu` (`P95 ≈ 0.50 ms`), không khác biệt giữa các phương án `B/C/D`.
- Chưa đo với micro thật và môi trường ồn sân bay thực tế (**CHƯA THU THẬP**).


---

## 6. Phụ lục Đối chứng Sâu: Công thức C — `(alpha=15, th=70)` vs `(alpha=20, th=80)` và Vai trò của `priority`

### 6.1. Bảng đối chứng đầy đủ khi bật/tắt `priority` (`noprio`, `pm ∈ {0, 5, 10, 15}`)

| Cấu hình | Biến thể `priority` | DEV Exact (`254`) | DEV Valid (`156`) | DEV Act | DEV Tgt | DEV OOS Rej (`98`) | DEV FAR_OOS | DEV `wm` | DEV `wi` | TEST Exact (`110`) | TEST Valid (`68`) | TEST FAR_OOS | TEST `wm` | REAL `22_10_c7` Exact (`80`) | REAL Valid (`64`) | REAL FAR_OOS | REAL `wm` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `C(15, 70)` | **`noprio`** | 96.06% | 95.51% | 97.64% | 96.49% | 96.94% | 2.04% | 4 | 0 | 95.45% | 95.59% | 0.00% | 0 | 93.75% | 93.75% | 6.25% | 1 |
| `C(15, 70)` | `pm = 0` | 96.06% | 95.51% | 97.64% | 96.49% | 96.94% | 2.04% | 4 | 0 | 95.45% | 95.59% | 0.00% | 0 | 93.75% | 93.75% | 6.25% | 1 |
| `C(15, 70)` | `pm = 5` | 96.06% | 95.51% | 97.64% | 96.49% | 96.94% | 2.04% | 4 | 0 | 95.45% | 95.59% | 0.00% | 0 | 93.75% | 93.75% | 6.25% | 1 |
| `C(15, 70)` | `pm = 10` | 96.06% | 95.51% | 97.64% | 96.49% | 96.94% | 2.04% | 4 | 0 | 95.45% | 95.59% | 0.00% | 0 | 95.00% | 95.31% | 6.25% | 1 |
| `C(15, 70)` | `pm = 15` | 96.06% | 95.51% | 97.64% | 96.49% | 96.94% | 2.04% | 4 | 0 | 95.45% | 95.59% | 0.00% | 0 | 95.00% | 95.31% | 6.25% | 1 |
| `C(20, 80)` | **`noprio`** | 94.49% | 91.67% | 97.24% | 91.23% | 98.98% | 0.00% | 2 | 0 | 95.45% | 95.59% | 0.00% | 0 | 95.00% | 93.75% | 0.00% | 0 |
| `C(20, 80)` | `pm = 0` | 94.49% | 91.67% | 97.24% | 91.23% | 98.98% | 0.00% | 2 | 0 | 95.45% | 95.59% | 0.00% | 0 | 95.00% | 93.75% | 0.00% | 0 |
| `C(20, 80)` | `pm = 5` | 94.49% | 91.67% | 97.24% | 91.23% | 98.98% | 0.00% | 2 | 0 | 95.45% | 95.59% | 0.00% | 0 | 95.00% | 93.75% | 0.00% | 0 |
| `C(20, 80)` | `pm = 10` | 94.49% | 91.67% | 97.24% | 91.23% | 98.98% | 0.00% | 2 | 0 | 95.45% | 95.59% | 0.00% | 0 | 95.00% | 93.75% | 0.00% | 0 |
| `C(20, 80)` | `pm = 15` | 94.49% | 91.67% | 97.24% | 91.23% | 98.98% | 0.00% | 2 | 0 | 95.45% | 95.59% | 0.00% | 0 | 95.00% | 93.75% | 0.00% | 0 |

### 6.2. Đánh giá vai trò của `priority` — Đề xuất loại bỏ `priority`

- **Với `C(20, 80)`:** Mọi chỉ số trên cả 3 tập (`dev`, `test`, `real_22_10_c7`) **hoàn toàn đồng nhất** giữa `noprio` và `pm = 0, 5, 10, 15`. Chỉ có 3 câu thay đổi nhãn ý định (`V130`, `V027`, `V046`), trong đó `V130` sai ở cả hai nhánh, còn trên `V027` (`"Cổng A3 ở đâu ạ"`) và `V046` (`"Tôi muốn đi vệ sinh quá"`) thì `noprio` giữ đúng ý định ngữ nghĩa (`ask_gate_location`, `ask_toilet`) thay vì bị `guide_me` (`priority=3`) ghi đè.
- **Với `C(15, 70)`:** `dev` và `test` **hoàn toàn đồng nhất** giữa `noprio` và `pm = 0, 5, 10, 15` (`action_acc`, `target_acc`, `FAR_OOS`, `wm` không đổi). Trên `real_22_10_c7`, chênh lệch `+1` câu ở `pm=10/15` chỉ đến từ `R08` (`"Cho tôi tới cổng B2"`): `noprio` chọn `ask_gate_location` (`100.0`, `navigate -> gate_b2`), còn `pm=10` ghi đè sang `guide_me` (`91.91`, vẫn `navigate -> gate_b2`) — **hành động và đích hoàn toàn như nhau**.
- **Kết luận & Đề xuất:** Cơ chế `priority` / `priority_margin` **không mang lại cải thiện thực chất nào** về độ chính xác hành động hay an toàn OOS khi dùng công thức C ở ngưỡng cao (`70`/`80`). Đề xuất **loại bỏ `priority` và `priority_margin`** khi chốt tham số cuối cùng, chỉ chọn ý định theo điểm cao nhất để đơn giản hóa mô hình và loại bỏ một siêu tham số không có lợi ích thực nghiệm.

### 6.3. Toàn bộ các ID câu xử lý khác nhau giữa `C(15, 70)` và `C(20, 80)`

- Trên tập **`test` (`110` câu):** **0 câu khác nhau** giữa `C(15, 70)` và `C(20, 80)` (ở cả `noprio` lẫn `pm=10`).
- Trên tập **`dev` (`254` câu)** và **`real_22_10_c7` (`80` câu)**: tổng cộng `10` câu (`11` nếu tính `R08` ở chế độ `noprio`), phân nhóm đầy đủ:

1. **Câu hợp lệ bị từ chối thành `unknown` ở `C(20, 80)` (nhưng ĐÚNG ở `C(15, 70)`):**
   - `V028` (`dev`): `"Cổng a bốn ở chỗ nào"` — `C(15,70)` đúng (`navigate -> gate_a4`, `75.5`), `C(20,80)` từ chối (`unknown`).
   - `V029` (`dev`): `"Cổng bê một ở đâu vậy bạn"` — `C(15,70)` đúng (`navigate -> gate_b1`, `75.5`), `C(20,80)` từ chối (`unknown`).
   - `V031` (`dev`): `"Cổng số mười lăm ở đâu"` — `C(15,70)` đúng (`navigate -> gate_15`, `76.6`), `C(20,80)` từ chối (`unknown`).
   - `V181` (`dev`): `"Cổng B9 ở đâu vậy"` — `C(15,70)` đúng (`place_not_found`, `75.5`), `C(20,80)` trả `unknown` (không báo điểm chưa hỗ trợ).
   - `V184` (`dev`): `"Cổng A10 ở chỗ nào"` — `C(15,70)` đúng (`place_not_found`, `75.5`), `C(20,80)` trả `unknown`.
   - `V191` (`dev`): `"Cổng 99 chỗ nào thế"` — `C(15,70)` đúng (`place_not_found`, `75.5`), `C(20,80)` trả `unknown`.
   - `R11` (`real_22_10_c7`): `"Tôi muốn đến cổng B3"` — `C(15,70)` đúng (`navigate -> gate_b3`, `75.5`), `C(20,80)` từ chối (`unknown`).
2. **Câu phát sinh hành động ngoài ý muốn ở `C(15, 70)` (nhưng ĐÚNG `unknown` ở `C(20, 80)`):**
   - `V228` (`dev`): `"Chính sách hoàn vé máy bay thế nào"` — `C(15,70)` phát sai `ask_checkin / navigate -> checkin` (`74.0`), `C(20,80)` đúng (`unknown`).
   - `V256` (`dev`): `"Nghiêm túc quá vậy bạn ơi"` — `C(15,70)` phát sai `ask_checkin / navigate` (`noprio`) hoặc `resume_robot / resume` (`pm=10`, `75.5`), `C(20,80)` đúng (`unknown`).
   - `R68` (`real_22_10_c7`): `"Chính sách hoàn vé máy bay thế nào"` — `C(15,70)` phát sai `ask_checkin / navigate -> checkin` (`74.0`, tạo nên `wm = 1` trên tập `80` câu), `C(20,80)` đúng (`unknown`, `wm = 0`).
3. **Câu nhận dạng khác nhãn ý định nhưng cùng hành động và điểm đến (chỉ ở `noprio`):**
   - `R08` (`real_22_10_c7`): `"Cho tôi tới cổng B2"` — `C(15,70)_noprio` chọn `ask_gate_location` (`100.0`, `navigate -> gate_b2`), `C(20,80)_noprio` chọn `guide_me` (`106.9`, `navigate -> gate_b2`).
4. **Câu xác định sai điểm đến giữa hai cấu hình:** **0 câu** (không có câu nào hai cấu hình đều ra `navigate` nhưng khác `target`).

### 6.4. Phân tích nguyên nhân gốc của các ca sai (đặc biệt `R68` và nhóm `75.49%`)

- **Nguyên nhân chung do trọng số OOV mặc định `1.0` trong `_score_one()` (đã đính chính kiểm tra tồn tại `checkin`):**
  - `R68` / `V228` (`"Chính sách hoàn vé máy bay thế nào"`): từ nội dung `['chinh', 'sach', 'hoan', 've', 'may', 'bay']`. Ba từ ngoài từ điển (`chinh`, `sach`, `hoan`) nhận trọng số mặc định `1.0` (tổng `3.0`), trong khi ba từ `ve` (`3.0794`), `may` (`3.0794`), `bay` (`2.3863`) trùng từ vựng `ask_checkin` (tổng `8.5451`) $\Rightarrow S_{\text{base}} = 8.5451 / 11.5451 = 74.02\%$.
  - **Đính chính quan trọng (`CONFIRMED` từ `places.json:23-41` và `nlu.py:660-661, 681`):** Danh mục thực tế `places.json` (`22_10_c7`) **CÓ tồn tại** địa điểm `checkin` (`quầy làm thủ tục`, $x=79.325, y=31.425$), và `nlu.py` **CÓ kiểm tra** `exists = intent['place'] in self.places` (nếu địa điểm không tồn tại sẽ trả `place_not_found`, `action=None`). Do đó ở `C(15, 70)`, `R68` phát sinh `action='navigate', target='checkin'` (`wm = 1`) thuần túy vì $74.02 \ge 70.0$ và `checkin` thực sự có trong `places.json`; dưới cấu hình chốt **`C(20, 80)`**, $74.02 < 80.0$ nên `R68` bị chặn thành `unknown` (`wm = 0`).
  - `V256` (`"Nghiêm túc quá vậy bạn ơi"`): sau lọc stopwords chỉ còn `['nghiêm', 'tuc']`; từ `'tuc'` (`3.0794`, từ `"tiếp tục"`/`"thủ tục"`) chia cho `3.0794 + 1.0` tạo ra $S_{\text{base}} = 75.49\%$.
  - **Nhóm 7 câu cổng bị rớt ở `C(20, 80)` (`R11`, `V028`, `V029`, `V031`, `V181`, `V184`, `V191`):** Vì mã cổng `b3`, `a4`, `b9`, `a10`, `99` hoặc chữ đọc `bê`, `bôn`, `mươi`, `lăm` không nằm trong câu mẫu của `intents.json` nên nhận trọng số mặc định `1.0`, kéo điểm về đúng `75.49%` (`3.0794 / 4.0794`) hoặc `76.65%` (`6.5643 / 8.5643`) — nằm ngay giữa hai ngưỡng `70` và `80`!

### 6.5. Định nghĩa chính xác tử số và mẫu số các chỉ số (`run_scoring_survey.py:compute_metrics`)

- **`DEV Valid` (`valid_exact_acc`):**
  $$\text{Valid Exact Acc} = \frac{\left|\{i \in \mathcal{D} : y^{\text{intent}}_i \neq \text{unknown} \land \hat{y}^{\text{intent}}_i \in \mathcal{A}_i \land \hat{y}^{\text{action}}_i = y^{\text{action}}_i \land (\hat{y}^{\text{target}}_i, \hat{y}^{\text{cat}}_i) = (y^{\text{target}}_i, y^{\text{cat}}_i)\}\right|}{\left|\{i \in \mathcal{D} : y^{\text{intent}}_i \neq \text{unknown}\}\right|} \times 100\%$$
  - Mẫu số: `156` (DEV), `68` (TEST), `64` (REAL `22_10_c7`).
- **`FAR_OOS` (`far_oos`):**
  $$\text{FAR}_{\text{OOS}} = \frac{\left|\{i \in \mathcal{D} : y^{\text{intent}}_i = \text{unknown} \land \hat{y}^{\text{action}}_i \neq \text{None}\}\right|}{\left|\{i \in \mathcal{D} : y^{\text{intent}}_i = \text{unknown}\}\right|} \times 100\%$$
  - Mẫu số: `98` (DEV), `42` (TEST), `16` (REAL `22_10_c7`).
- **`wm` (`wrong_motion_action_count`):** Số đếm nguyên (không chia tỷ lệ) các câu trên toàn tập $\mathcal{D}$ mà NLU phát sinh **hành động chuyển động** $\hat{y}^{\text{action}}_i \in \{\text{navigate}, \text{replace}, \text{pause}, \text{resume}, \text{cancel}\}$ nhưng sai hành động hoặc sai đích/danh mục:
  $$\text{wm} = \left|\left\{i \in \mathcal{D} : \hat{y}^{\text{action}}_i \in \mathcal{M} \land \big(\hat{y}^{\text{action}}_i \neq y^{\text{action}}_i \lor (\hat{y}^{\text{target}}_i, \hat{y}^{\text{cat}}_i) \neq (y^{\text{target}}_i, y^{\text{cat}}_i)\big)\right\}\right|$$
  (Bao gồm cả câu OOS phát nhầm hành động chuyển động lẫn câu hợp lệ bị sai hành động chuyển động hoặc sai đích).

### 6.6. Kỷ luật tách tập `dev` / `test`
- Mọi bước quét và xếp hạng 160 cấu hình Stage 1 và 30 cấu hình Stage 2 chỉ sử dụng tập `dev` (`254` câu). Tập `test` (`110` câu) và tập `real_22_10_c7` (`80` câu) chỉ dùng để đối chứng đánh giá độc lập.
- Nếu người dùng chỉ chọn giữa hai cấu hình đã cố định (`C(15,70)` vs `C(20,80)` kèm bật/tắt `priority`), không cần tạo lại dữ liệu. Ngược lại, nếu tiếp tục sửa thuật toán/từ vựng/quy tắc (ví dụ xử lý trọng số OOV hoặc kiểm tra `default_target` trên `places.json`) dựa trên phân tích lỗi đã công bố, **bắt buộc xây dựng một tập kiểm tra độc lập mới (`test_v2`)** để đánh giá khách quan.


---

## 7. Kết quả Áp dụng Chính thức vào `NluEngine` Sản phẩm (`C(20, 80)`, Loại bỏ `priority`) và Đánh giá trên Tập Độc lập Mới `dataset_independent_v2.json`

- **Cấu hình chính thức đã áp dụng vào `nlu.py` và `intents.json`:**
  - Công thức: $S_{\text{new}} = S_{\text{base}} + 20L$ (`L = 0` nếu không khớp `boost_keywords`).
  - Ngưỡng chấp nhận: `threshold = 80.0`.
  - Loại bỏ hoàn toàn `priority` và `priority_margin` khỏi `nlu.py` và `intents.json`.
  - **Quy tắc phá hòa tất định khi điểm bằng nhau tuyệt đối** (sai số $\le 10^{-9}$): ưu tiên chỉ số khai báo nhỏ hơn trong `intents.json` (`sorted(..., key=lambda item: (-round(score, 9), idx))`), không sử dụng `priority` dưới tên khác và không hỏi xác nhận chỉ vì hai ý định có điểm gần nhau.
- **Các bản sửa nguyên nhân gốc đi kèm (giữ nguyên $\alpha=20$, ngưỡng $80$):**
  1. **Sửa lỗi `STOPWORDS` trong `nlu.py`:** Loại `'lam'`, `'ơn'` (vốn bị tách nhầm từ cụm lịch sự `"làm ơn"`) và `'chưa'` khỏi danh sách stopwords đơn từ; bổ sung đại từ/từ xưng hô thuần túy `'chúng'`, `'ta'`, `'robot'` vào `STOPWORDS` để câu hỏi trạng thái (`"Chúng ta đã tới chưa bạn?"`, `"Đang đi đâu đấy robot?"`) tuyệt đối không thể nhận nhầm thành `resume_robot`.
  2. **Chuẩn hóa mã cổng về token slot `_gate_` (`delexicalize_gate_codes()`):** Mở rộng mã cổng dạng đọc nói và quy đổi mã cổng số dương (`[a-d][1-9]\d?`, `cổng [1-9]\d?`) về token `_gate_` trong `_build_vocab()` và `match_intent()` để các cổng thực tế không nằm trong câu mẫu (như `B3`, `A4`, `bê một`, `số 15`) không bị phạt trọng số OOV `1.0`.
  3. **Bổ sung cụm đối xứng trong `intents.json`:** Thêm `"đưa tôi tới"` (đã là câu mẫu số 2 của `guide_me`), `"bàn thông tin"` (alias có sẵn của `info_desk` trong `places.json`), `"đang đi đâu đấy/vậy/thế"` (đối xứng với câu mẫu `ask_status`).
  4. **Giữ nhánh quy tắc đổi đích thiếu dấu (`is_replace_prefix`):** Khi câu chứa tiền tố đổi đích rõ ràng và trích xuất đúng 1 điểm đến (`len(targets) == 1`), vẫn nhận `replace_target` kể cả khi Faster-Whisper mất dấu phụ (`"doi sang cong b2"`).

### 7.1. Đánh giá trực tiếp bằng `NluEngine` sản phẩm (`eval_production_nlu_and_v2.py`)

| Tập dữ liệu (phân loại bằng chứng) | Số câu | Exact Match | Valid Exact | Action Acc | Target Acc | OOS Rej | FAR_OOS | `wm` | `wi` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `dev` (`places_sim.json`, văn bản offline — tập chọn) | 254 | 97.24% | 96.15% | 98.82% | 96.49% | 98.98% | 0.00% | 1 (`V040`) | 0 |
| `test` (`places_sim.json`, văn bản offline — đối chứng) | 110 | 97.27% | 98.53% | 100.00% | 100.00% | 95.24% | 0.00% | 0 | 0 |
| `real_80` (`places.json` `22_10_c7`, văn bản chức năng — có 19 câu trùng `dev/test`) | 80 | 98.75% | 98.44% | 100.00% | 100.00% | 100.00% | 0.00% | 0 | 0 |
| **`independent_v2` (`places.json` `22_10_c7`, văn bản độc lập mới — `0` câu trùng, chạy 1 lần)** | **120** | **94.17%** | **92.71%** | **95.00%** | **86.05%** | **100.00%** | **0.00%** | **0** | **0** |
| Mẫu Faster-Whisper đã lưu (`faster_whisper_verification.log`) | 4 | 100.00% (`4/4`) | 100.00% (`1/1`) | 100.00% | — | 100.00% (`3/3`) | 0.00% | 0 | 0 |

> **Cảnh báo diễn giải:** `FAR_OOS = 0.00%` chỉ có nghĩa là không có câu ngoài phạm vi nào trong các tập văn bản kiểm tra hiện tại phát sinh hành động giả — **không đồng nghĩa với nhận dạng đúng 100% hay robot tuyệt đối an toàn** (trên tập độc lập `independent_v2`, vẫn có `7/96` câu hợp lệ bị từ chối thành `unknown` do mang thêm từ bổ ngữ chưa có trong từ điển như `"ngay bây giờ"`, `"nằm ở lối nào"`, `"đi hướng nào"`; và trên thực tế còn chịu nhiễu nhận dạng giọng nói micro thật).

### 7.2. Bảng 23 ý định cập nhật cho `"Dẫn tôi đến cổng B1"` trên `places.json` (`22_10_c7`) bằng `NluEngine` sản phẩm

- **Đầu vào:** `"Dẫn tôi đến cổng B1"` $\rightarrow$ chuẩn hóa: `"dân tôi đên công b1"` $\rightarrow$ slot cổng: `"dân tôi đên công _gate_"` $\rightarrow$ từ nội dung: `['dân', 'công', '_gate_']`.
- **DF / IDF ($N = 23$):** `'dân'` ($df=5, \text{IDF}=2.386294$), `'công'` ($df=2, \text{IDF}=3.079442$), `'_gate_'` ($df=2, \text{IDF}=3.079442$); tổng $W_{\text{total}} = 8.545178$.
- **Điểm 23 ý định:**
  - `guide_me` (`action='navigate'`): khớp `['dân', 'công', '_gate_']`, $S_{\text{base}} = 100.00$, khớp boost `"dân tôi đên"` ($L=3$) $\Rightarrow$ **`160.00`** (đạt ngưỡng `80.0` $\rightarrow$ `navigate`, `target='gate_b1'`).
  - `ask_gate_location` (`navigate`): khớp `['công', '_gate_']`, $S_{\text{base}} = 72.07, L = 0 \Rightarrow 72.07$.
  - `capability` (`help`), `ask_checkin` (`navigate`), `cancel_robot` (`cancel`), `ask_status` (`status`): khớp `['dân']`, $S_{\text{base}} = 27.93, L = 0 \Rightarrow 27.93$.
  - 17 ý định còn lại: `0.00`.
