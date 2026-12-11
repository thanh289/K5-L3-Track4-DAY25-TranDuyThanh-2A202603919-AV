# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: TranDuyThanh
- MSSV: 2A202603919
- Repo: https://github.com/thanh289/K5-L3-Track4-DAY25-TranDuyThanh-2A202603919-AV

Mọi số đo thực nghiệm dưới đây được trích trực tiếp từ `src/av/results.json` và `src/av/results/*.csv` (sinh từ `av_lab/solution.py`, `solution_sha = 5d415e08c024`). Mọi kết quả là kết quả **mô phỏng** trong AI20K-AV-SIM (có bọc hàng đợi trễ actuator bên ngoài qua `av_lab/delay.py`, không phải tính năng của AV-SIM gốc), không suy ra cho xe thật.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | Mình đoán plan_parking sẽ đỗ thành công 3/3 bãi (hợp lệ, tới đích, không va chạm) với độ cong lớn nhất <= 0,40 1/m, vì bước làm phồng giảm dần từ 2 xuống 0 ô giữ khoảng an toàn quanh xe đỗ, rút gọn đường thẳng có biên ngang 0,3 m và bo góc fillet bán kính 3 m tạo độ cong ~0,33 1/m nhỏ hơn giới hạn 0,40 1/m. | Đỗ thành công 3/3 bãi (hợp lệ, tới đích, không va chạm ở tốc độ 1,5 m/s); độ cong lớn nhất đo được là 0,331 / 0,319 / 0,333 1/m (đều ≤ 0,40 1/m). | Đúng | Làm phồng vật cản theo lưới cùng biên ngang 0,3 m giữ đủ khoảng trống cho thân xe, còn cung bo `fillet` bán kính 3,0 m giữ độ cong đỉnh xấp xỉ $1/3 \approx 0{,}333\text{ m}^{-1} \le 0{,}40\text{ m}^{-1}$, nên bộ bám đường pure pursuit ở 1,5 m/s bám an toàn qua mọi khúc cua vào ô đích. |
| A | Mình đoán ở tốc độ cao (23-30 m/s) và trễ actuator 0,2-0,3 s, Stanley sẽ mất ổn định và hỏng (off_road hoặc CTE rms tăng vọt) trước pure pursuit, vì Stanley đo sai số trực tiếp tại trục trước không có khoảng nhìn trước lớn, còn pure pursuit có look-ahead l_d = max(4, 0.5*v) tỷ lệ với tốc độ giúp giảm độ lợi tương đương và làm mượt phản hồi pha khi quãng đường trễ v*tau lớn. | Ở tốc độ 23 m/s và 30 m/s, tại mức trễ 0,2 s, Stanley đã hỏng `off_road` (CTE rms lần lượt 0,326 m và 0,360 m; `jerk_max_settled` 450,1 và 501,6 m/s³), trong khi pure pursuit vẫn hoàn thành (`goal`) ở cả 15, 23, 30 m/s tại trễ 0,2 s (CTE rms 0,015 / 0,023 / 0,027 m) và chỉ hỏng `off_road` ở trễ 0,3 s. | Đúng | Tại tốc độ 23–30 m/s và trễ 0,2 s, quãng đường trễ $v\tau = 4{,}6\text{–}6{,}0\text{ m}$ lớn hơn nhiều so với nửa trục cơ sở $1{,}4\text{ m}$ của điểm đo Stanley nhưng vẫn nhỏ hơn khoảng nhìn trước $l_d = 11{,}5\text{–}15{,}0\text{ m}$ của pure pursuit, nên Stanley mất biên dự trữ pha và dao động phân kỳ sớm hơn pure pursuit. |
| B | Mình đoán bộ tham số (k_lat, k_soft) tối ưu trên seed tuning ở trễ 0,1 s sẽ hoàn thành 4/4 seed eval và đạt ngưỡng CTE rms <= 0,30 m ở trễ 0 s, nhưng ở trễ 0,2-0,3 s thì CTE rms sẽ tăng mạnh và dễ hỏng off_road hoặc va chạm do trễ pha làm vòng phản hồi Stanley dao động quá lố khi đổi làn và qua khúc cua. | Tham số chọn trên seed tuning ở trễ 0,1 s là `k_lat = 2,5`, `k_soft = 1,0`. Trên 4 seed eval: ở trễ 0 s hoàn thành 4/4 với trung vị CTE rms = 0,223 m (≤ 0,30 m); ở trễ 0,1 s hoàn thành 4/4 (CTE rms = 0,222 m); nhưng ở trễ 0,2 s và 0,3 s hoàn thành 0/4 (đều `off_road`, trung vị CTE rms tăng lên 0,280 m và 0,383 m, `jerk_max_settled` vọt lên 195,68 và 261,43 m/s³). | Đúng | Việc chọn độ lợi lớn nhất (`k_lat = 2,5`, `k_soft = 1,0`) giúp giảm CTE khi trễ nhỏ (0–0,1 s), nhưng khi trễ tăng lên 0,2–0,3 s độ lợi lớn làm phản hồi trễ pha tại trục trước của Stanley khuếch đại dao động ngang dẫn đến lệch khỏi đường (`off_road`). |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở $\delta_{\max} = 0{,}55\text{ rad}$, trục cơ sở $L = 2{,}8\text{ m}$:
  $$R = \frac{L}{\tan(\delta_{\max})} = \frac{2{,}8}{\tan(0{,}55)} = \frac{2{,}8}{0{,}613105} \approx 4{,}567\text{ m},$$
  tức độ cong quay lớn nhất của trục sau xe là $\kappa_{\text{xe}} = 1/R = \tan(0{,}55)/2{,}8 \approx 0{,}219\text{ m}^{-1}$.
- So với bán kính fillet $3{,}0\text{ m}$ của `plan_parking` ($\kappa_{\text{fillet}} = 1/3{,}0 \approx 0{,}333\text{ m}^{-1}$) và giới hạn độ cong $0{,}40\text{ m}^{-1}$ của `check_path`: cung bo bán kính $3{,}0\text{ m}$ đạt yêu cầu $\kappa \le 0{,}40\text{ m}^{-1}$ của `check_path`, nhưng chặt hơn bán kính quay nhỏ nhất thực tế của xe ($4{,}567\text{ m}$). Vì vậy khi xe bám đường ở $1{,}5\text{ m/s}$, xe không thể ôm sát hoàn toàn cung $3{,}0\text{ m}$ với sai số bằng 0 mà bị dạt góc một khoảng nhỏ (`max_cte` khoảng 0,311–0,344 m); tuy nhiên nhờ bước làm phồng lưới và biên an toàn ngang $0{,}3\text{ m}$ khi rút gọn/bo góc, xe vẫn không va chạm và vào được ô đỗ trên cả 3/3 bãi.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| 12404794941401389571 | True | 0,331 | 33,7 | True (`max_cte` = 0,342 m, 22,55 s) |
| 17670456530910147108 | True | 0,319 | 39,9 | True (`max_cte` = 0,311 m, 26,75 s) |
| 17114163462808440764 | True | 0,333 | 41,1 | True (`max_cte` = 0,344 m, 27,35 s) |

Nhận xét: Cả 3/3 bãi đỗ của MSSV `2A202603919` đều đạt đường hợp lệ, không va chạm và bám tới đích ở tốc độ 1,5 m/s. Độ cong lớn nhất đo được nằm trong khoảng 0,319–0,333 1/m (đều dưới ngưỡng 0,40 1/m và khớp lý thuyết $1/3 \approx 0{,}333\text{ m}^{-1}$ của cung fillet 3 m), trong khi độ lệch lớn nhất khi bám đường `max_cte` là 0,311–0,344 m phản ánh đúng giới hạn hình học do $R_{\min} \approx 4{,}567\text{ m} > 3{,}0\text{ m}$.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, seed tuning đầu tiên (`12236743475386290398`), trễ actuator bọc ngoài qua hàng đợi FIFO trong `av_lab/delay.py`.

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok / 0,015 | ok / 0,015 | ok / 0,015 | off_road / 0,378 |
| pure pursuit | 23 | ok / 0,023 | ok / 0,023 | ok / 0,023 | off_road / 0,443 |
| pure pursuit | 30 | ok / 0,029 | ok / 0,027 | ok / 0,027 | off_road / 0,518 |
| Stanley | 15 | ok / 0,056 | ok / 0,056 | ok / 0,056 | off_road / 0,387 |
| Stanley | 23 | ok / 0,080 | ok / 0,080 | off_road / 0,326 | off_road / 0,325 |
| Stanley | 30 | ok / 0,095 | ok / 0,095 | off_road / 0,360 | off_road / 0,350 |

- Luật hỏng trước: Ở tốc độ 23 m/s và 30 m/s, **Stanley** hỏng trước (`completed = False`, lý do `off_road`) ngay tại mức trễ $\tau = 0{,}2\text{ s}$ (với CTE rms = 0,326 m, `jerk_max_settled` = 450,1 m/s³ ở 23 m/s; và CTE rms = 0,360 m, `jerk_max_settled` = 501,6 m/s³ ở 30 m/s), trong khi ở cùng tốc độ 23 m/s và 30 m/s tại trễ $\tau = 0{,}2\text{ s}$, **pure pursuit** vẫn hoàn thành (`completed = True`) với CTE rms chỉ 0,023 m (23 m/s) và 0,027 m (30 m/s). Ở các trạng thái chưa hỏng ($\tau \in \{0; 0{,}1\}\text{ s}$ tại 15, 23, 30 m/s), pure pursuit cũng đạt CTE rms nhỏ hơn Stanley (ví dụ tại 23 m/s, trễ 0 s: pure pursuit đạt CTE rms = 0,023 m so với Stanley 0,080 m; tại 30 m/s, trễ 0,1 s: pure pursuit đạt 0,027 m so với Stanley 0,095 m). Tại mức trễ $\tau = 0{,}3\text{ s}$, cả pure pursuit lẫn Stanley đều hỏng `off_road` ở cả 3 tốc độ 15, 23 và 30 m/s.
- Cơ chế: Quãng xe đi được trong thời gian trễ $v \cdot \tau$:
  - Ở $v = 23\text{ m/s}, \tau = 0{,}2\text{ s}$: $v \cdot \tau = 23 \times 0{,}2 = 4{,}6\text{ m}$ (4 bước lệnh ở 20 Hz); ở $\tau = 0{,}3\text{ s}$: $v \cdot \tau = 23 \times 0{,}3 = 6{,}9\text{ m}$.
  - Ở $v = 30\text{ m/s}, \tau = 0{,}2\text{ s}$: $v \cdot \tau = 30 \times 0{,}2 = 6{,}0\text{ m}$; ở $\tau = 0{,}3\text{ s}$: $v \cdot \tau = 30 \times 0{,}3 = 9{,}0\text{ m}$.
  - Ở $v = 15\text{ m/s}, \tau = 0{,}2\text{ s}$: $v \cdot \tau = 15 \times 0{,}2 = 3{,}0\text{ m}$; ở $\tau = 0{,}3\text{ s}$: $v \cdot \tau = 4{,}5\text{ m}$.
  Khoảng nhìn trước của pure pursuit là $l_d = \max(4, 0{,}5 v) = 7{,}5\text{ m}$ (ở 15 m/s), $11{,}5\text{ m}$ (ở 23 m/s) và $15{,}0\text{ m}$ (ở 30 m/s) — tương đương thời gian nhìn trước hình học $0{,}5\text{ s}$. Trong khi đó, Stanley đo sai số ngang $e$ và sai số góc hướng $e_\psi$ trực tiếp tại **trục trước** (chỉ cách trọng tâm xe $L/2 = 1{,}4\text{ m}$, không có khoảng nhìn trước tăng theo tốc độ). Vì vậy khi có trễ $\tau = 0{,}2\text{ s}$ ở 23–30 m/s, quãng đường trễ $4{,}6\text{–}6{,}0\text{ m}$ vượt xa khoảng cách $1{,}4\text{ m}$ của trục trước, khiến lệnh lái tính từ sai số quá khứ bị lệch pha lớn so với trạng thái hiện tại, biến phản hồi âm thành phản hồi dương và khuếch đại dao động ngang thành `off_road`. Ngược lại, pure pursuit nhờ $l_d = 0{,}5 v$ lớn hơn $v\tau$ (tỉ số $v\tau / l_d = 0{,}4$ ở $\tau = 0{,}2\text{ s}$) và độ lợi góc lái hiệu dụng tỉ lệ nghịch $1/l_d^2$ nên giữ được biên dự trữ pha đến $\tau = 0{,}2\text{ s}$, chỉ mất ổn định khi $\tau$ tăng lên $0{,}3\text{ s}$ ($v\tau / l_d = 0{,}6$).
- Độ êm: So độ êm bằng `jerk_max_settled` (bỏ 1 giây đầu), không bằng `jerk_max` cả lượt, vì khi $\tau > 0$ hàng đợi trễ `DelayLine` ban đầu chứa $n = \text{round}(\tau / 0{,}05)$ lệnh `(0, 0)` (xe chạy trớn không lái, không tăng/giảm tốc), rồi lệnh điều khiển thực đầu tiên đến đột ngột như một bước nhảy làm `jerk_max` cả lượt nhảy vọt lên 36,15–60,25 m/s³ giống nhau ở mọi luật lái (ví dụ tại 23 m/s, trễ 0,1 s, cả pure pursuit và Stanley đều có `jerk_max = 36,15 m/s³`, nhưng `jerk_max_settled` chỉ là 1,18 m/s³ cho pure pursuit và 1,26 m/s³ cho Stanley).

## 3. Controller cao tốc (TN B)

Quy trình chạy chuẩn một lần duy nhất (`attempt = 1` cho `tune` và `eval`, không cần chạy lại).

- Tham số chọn trên 4 seed tuning ở trễ 0,1 s (tốc độ đặt $v_{\text{set}} = 23\text{ m/s}$): `k_lat` = 2,5, `k_soft` = 1,0. Lý do (theo `results/tune.csv`): cả 9 tổ hợp `(k_lat, k_soft)` đều hoàn thành 4/4 seed tuning ở trễ 0,1 s, và tổ hợp `(2,5; 1,0)` đạt trung vị CTE rms thấp nhất là 0,221 m (so với 0,236–0,241 m ở `k_lat = 0,8`; 0,225–0,226 m ở `k_lat = 1,5`; và 0,221–0,222 m ở `k_lat = 2,5`, `k_soft ∈ {2,0; 4,0}`).
- Kết quả trên 4 seed eval (`5744224249817935085`, `10616130175763394056`, `6935160719759421945`, `10767138899907956507`) ở trễ 0 s, tốc độ đặt 23 m/s, có xe khác (trung vị 4 seed từ `eval.quality.medians`):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | Đạt |
| CTE rms (m) | 0,223 (0,222658) | ≤ 0,30 | Đạt |
| `jerk_max_settled` (m/s³) | 6,27 (6,272) | ≤ 8 | Đạt |
| Gia tốc ngang lớn nhất (m/s²) | 1,06 (1,065) | ≤ 3,0 | Đạt |
| Thời gian hoàn thành (s) | 62,125 | | |

- Ở trễ 0,1 / 0,2 / 0,3 s trên 4 seed eval (với `k_lat = 2,5`, `k_soft = 1,0`, $v_{\text{set}} = 23\text{ m/s}$, không có safety filter):
  - **Trễ 0,1 s:** hoàn thành 4/4, trung vị tiến độ `progress_frac` = 1,000, CTE rms = 0,222 m, `jerk_max_settled` = 6,37 m/s³, `lat_acc_max` = 1,12 m/s² (vẫn giữ ổn định tương đương trễ 0 s).
  - **Trễ 0,2 s:** hoàn thành 0/4 (cả 4 lượt đều hỏng `off_road`), trung vị tiến độ `progress_frac` = 0,441, CTE rms = 0,280 m, `jerk_max_settled` = 195,68 m/s³, `lat_acc_max` = 51,19 m/s².
  - **Trễ 0,3 s:** hoàn thành 0/4 (cả 4 lượt đều hỏng `off_road`), trung vị tiến độ `progress_frac` = 0,404, CTE rms = 0,383 m, `jerk_max_settled` = 261,43 m/s³, `lat_acc_max` = 65,70 m/s².
  - **Vì sao:** Bộ tham số `(k_lat = 2,5; k_soft = 1,0)` được tối ưu tại trễ 0,1 s có độ lợi bám ngang cao nhất trên lưới quét (để nén CTE rms xuống 0,221 m khi hệ còn biên dự trữ pha). Theo đúng cơ chế ở mục 2, vì `Controller` bám quỹ đạo bằng Stanley đo tại trục trước không có bù trễ, khi tăng trễ lên 0,2–0,3 s (quãng đường trễ $v\tau \approx 4{,}6\text{–}6{,}9\text{ m}$ ở 23 m/s), độ lợi `k_lat = 2,5` cao càng làm phản hồi trễ pha khuếch đại dao động ngang dữ dội khi vào khúc cua ($s \approx 400\text{–}440\text{ m}$), khiến xe mất ổn định và văng khỏi đường (`off_road`).

## 4. Giới hạn

1. **Chỉ là mô phỏng với mô hình xe đạp động học đơn giản hoá:** Toàn bộ số đo lấy từ AI20K-AV-SIM và bộ bọc trễ FIFO `av_lab/delay.py` (trễ hằng số theo bội số $0{,}05\text{ s}$), bỏ qua độ trượt lốp (slip angle), động lực học thân xe, ma sát mặt đường và trễ cảm biến/cơ cấu chấp hành biến thiên — do đó không thể suy ra trực tiếp ngưỡng an toàn cho xe thật.
2. **Phạm vi kịch bản và cỡ mẫu nhỏ:** TN A chỉ quét trên một seed đường trống duy nhất (`12236743475386290398`, một khúc cua trái cố định), còn TN B chỉ đánh giá trên 4 seed eval với các xe khác chạy theo kịch bản định trước không phản ứng lại xe ego; kết quả có thể khác đáng kể trên đường cong gắt hơn, giao thông đông đúc hơn hoặc có nhiễu cảm biến lớn hơn.
3. **Controller và safety filter không nhận biết trễ actuator:** Cả `Controller` (Stanley) lẫn `safety_filter` đều tính lệnh dựa trên trạng thái hiện tại mà không dự báo trạng thái sau khoảng trễ $\tau$ qua hàng đợi lệnh đã gửi (khác với `MpcKeeper` khi bật `comp_delay = tau`), nên khi $\tau \ge 0{,}2\text{ s}$ controller gốc mất ổn định hoàn toàn (0/4) và ngay cả khi bật safety filter thì `lat_acc_max` vẫn vượt nhẹ giới hạn thiết kế $3{,}0\text{ m/s}^2$ (lên 3,16–3,51 m/s²).

Thảo luận diffusion planner: Nếu thay planner viết tay bằng diffusion planner học từ dữ liệu nhưng vẫn giữ nguyên controller bám quỹ đạo phía dưới (Stanley, pure pursuit hoặc MPC không bù trễ), thì kết quả mất ổn định do trễ actuator trong TN A **về bản chất không thay đổi**, vì nguyên nhân gây dao động phân kỳ nằm ở độ trễ pha $\omega\tau$ trong vòng điều khiển kín giữa lệnh lái và chuyển động bánh xe chứ không nằm ở hình dạng quỹ đạo tham chiếu (chỉ khi tầng điều khiển bù trễ trạng thái hoặc mô hình diffusion dự báo/sinh trực tiếp chuỗi hành động tính tới trễ mới khắc phục được). Trước khi gửi quỹ đạo do diffusion sinh ra cho xe, cần qua tầng kiểm tra xác định (kiểm tra va chạm hình học với các xe dự đoán, ràng buộc độ cong $\kappa \le \kappa_{\max}$, giới hạn gia tốc/jerk ngang, kết hợp bộ lọc an toàn như CBF-QP và quỹ đạo dự phòng phanh dừng an toàn).

## 5. Bonus

### 5.1. MPC (có và không bù trễ) trong TN A

Bảng so sánh `completed` / CTE rms (m) / `jerk_max_settled` (m/s³) trên đường trống, cùng seed `12236743475386290398` (trích từ `results/delay_sweep.csv`):

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| MPC (không bù trễ) | 15 | ok / 0,011 / 4,2 | ok / 0,011 / 3,9 | off_road / 0,324 / 102,3 | off_road / 0,278 / 96,7 |
| MPC (không bù trễ) | 23 | ok / 0,013 / 7,9 | ok / 0,014 / 7,2 | off_road / 0,341 / 241,4 | off_road / 0,361 / 233,4 |
| MPC (không bù trễ) | 30 | ok / 0,015 / 8,1 | ok / 0,016 / 8,7 | off_road / 0,356 / 314,9 | off_road / 0,407 / 326,7 |
| MPC (+ bù trễ `comp_delay = τ`) | 15 | — | ok / 0,014 / 4,8 | ok / 0,017 / 5,9 | ok / 0,020 / 6,4 |
| MPC (+ bù trễ `comp_delay = τ`) | 23 | — | ok / 0,018 / 9,4 | ok / 0,022 / 10,7 | ok / 0,027 / 12,0 |
| MPC (+ bù trễ `comp_delay = τ`) | 30 | — | ok / 0,020 / 8,7 | ok / 0,025 / 10,0 | ok / 0,030 / 11,0 |

Nhận xét so sánh:
- Ở trễ $\tau = 0\text{ s}$ và $0{,}1\text{ s}$ tại cả ba tốc độ 15, 23 và 30 m/s, **MPC không bù trễ** đạt CTE rms nhỏ nhất trong các luật (ví dụ ở 23 m/s, trễ 0 s: MPC đạt CTE rms = 0,013 m, so với pure pursuit 0,023 m và Stanley 0,080 m; ở 30 m/s, trễ 0,1 s: MPC đạt 0,016 m so với pure pursuit 0,027 m và Stanley 0,095 m), nhưng có `jerk_max_settled` cao hơn ở 15–23 m/s (7,9 m/s³ ở 23 m/s, trễ 0 s so với 1,1 m/s³ của pure pursuit và 1,2 m/s³ của Stanley).
- Ở trễ $\tau = 0{,}2\text{ s}$ và $0{,}3\text{ s}$, **MPC không bù trễ** hỏng `off_road` ở cả 3 tốc độ 15, 23 và 30 m/s (kể cả ở 15 m/s, trễ 0,2 s nơi Stanley và pure pursuit vẫn hoàn thành), vì bộ tối ưu tin tưởng mô hình dự báo phản ứng tức thời với lệnh $u_0$ nên phản ứng quá mạnh khi lệnh thực bị trễ.
- Ngược lại, **MPC có bù trễ** (`comp_delay = τ`, đẩy trạng thái $(e_y, e_\psi)$ qua hàng đợi lệnh đã gửi trước khi tối ưu) hoàn thành **9/9 lượt** ở mọi tốc độ 15, 23, 30 m/s và mọi mức trễ 0,1, 0,2, 0,3 s. Đặc biệt ở tốc độ 30 m/s và trễ 0,3 s (nơi pure pursuit, Stanley và MPC không bù trễ đều hỏng `off_road` với CTE rms 0,350–0,518 m), MPC có bù trễ vẫn về đích với CTE rms chỉ **0,030 m** và `jerk_max_settled` = **11,0 m/s³**.

### 5.2. Safety filter trong TN B

Bảng so sánh trung vị trên 4 seed eval (tham số `k_lat = 2,5`, `k_soft = 1,0`, $v_{\text{set}} = 23\text{ m/s}$, trích từ `results/eval.csv`):

| Trễ τ (s) | Không filter (`completed` / CTE rms / `jerk_max_settled` / `lat_acc_max`) | Có Safety filter (`completed` / CTE rms / `jerk_max_settled` / `lat_acc_max`) | Số bước kẹp ngang (4 seed) |
|---|---|---|---|
| 0,0 | 4/4 / 0,223 m / 6,27 m/s³ / 1,06 m/s² | 4/4 / 0,223 m / 6,27 m/s³ / 1,06 m/s² | 0, 0, 0, 0 |
| 0,1 | 4/4 / 0,222 m / 6,37 m/s³ / 1,12 m/s² | 4/4 / 0,222 m / 6,37 m/s³ / 1,12 m/s² | 0, 0, 0, 0 |
| 0,2 | 0/4 / 0,280 m / 195,68 m/s³ / 51,19 m/s² | 4/4 / 0,211 m / 60,11 m/s³ / 3,16 m/s² | 236, 257, 256, 266 |
| 0,3 | 0/4 / 0,383 m / 261,43 m/s³ / 65,70 m/s² | 4/4 / 0,355 m / 62,25 m/s³ / 3,51 m/s² | 535, 505, 504, 741 |

Đánh đổi của safety filter:
- Ở trễ 0 s và 0,1 s (tốc độ đặt 23 m/s), bộ điều khiển gốc vốn nằm trong vùng an toàn nên safety filter không can thiệp (`filter_lat_steps = 0`, `filter_brake_steps = 0`) và giữ nguyên hoàn toàn CTE rms (0,223 m / 0,222 m) cũng như `jerk_max_settled` (6,27 / 6,37 m/s³).
- Ở trễ 0,2 s và 0,3 s (tốc độ đặt 23 m/s), việc kẹp góc lái theo giới hạn gia tốc ngang $|\delta| \le \arctan(a_{\text{lat,max}} L / v^2)$ chặn đứng hiện tượng dao động phân kỳ, nâng tỉ lệ hoàn thành từ **0/4 lên 4/4** và kéo `lat_acc_max` từ 51,19 m/s² xuống 3,16 m/s² (ở 0,2 s) và từ 65,70 m/s² xuống 3,51 m/s² (ở 0,3 s).
- **Cái giá phải trả:** Safety filter đổi khả năng sống sót (`completed = 4/4`) lấy **độ êm và độ bám đường suy giảm rõ rệt** do lệnh lái bị kẹp liên tục dạng bật/tắt (236–266 bước ở trễ 0,2 s; 504–741 bước ở trễ 0,3 s): `jerk_max_settled` vẫn rất cao ở mức **60,11 m/s³** (trễ 0,2 s) và **62,25 m/s³** (trễ 0,3 s, gấp ~10 lần mức 6,27 m/s³ ở trễ 0 s), còn CTE rms ở trễ 0,3 s tăng lên **0,355 m** (vượt ngưỡng 0,30 m). Ngoài ra do filter không biết trễ actuator, `lat_acc_max` thực tế vẫn vượt nhẹ ngưỡng kẹp danh định 3,0 m/s².

### 5.3. Biểu đồ trình bày

Biểu đồ vẽ trực tiếp từ `src/av/results/delay_sweep.csv` và `src/av/results/eval.csv` bằng script `src/av/figures/plot.py`:

![TN A: CTE rms theo độ trễ actuator cho các luật lái](../../src/av/figures/delay_sweep_cte.png)

![TN B: So sánh Controller không có và có Safety filter trên 4 seed eval](../../src/av/figures/eval_safety_comparison.png)

## Ghi nhận hỗ trợ

Sử dụng trợ lý AI để hỗ trợ triển khai các khối TODO 1–7 và hai phần bonus (`mpc_step`, `safety_filter`) trong `src/av/av_lab/solution.py`, viết script vẽ biểu đồ `src/av/figures/plot.py`, chạy kiểm thử tự động và rà soát đối chiếu số liệu trong báo cáo. Mọi số đo đều do code trong repo tự sinh ra và đã kiểm chứng qua `pytest` và `verify.py --rerun`.
