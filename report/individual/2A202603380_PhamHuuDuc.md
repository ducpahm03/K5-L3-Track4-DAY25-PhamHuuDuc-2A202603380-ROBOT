# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Phạm Hữu Đức
- MSSV: 2A202603380
- Repo: https://github.com/ducpahm03/K5-L3-Track4-DAY25-PhamHuuDuc-2A202603380-ROBOT

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng numpy 2D của lab. Khi so sánh hay xếp hạng, ghi rõ **metric** (tỉ lệ tới đích, thời gian TB, CTE rms, khoảng hở nhỏ nhất...) và **điều kiện** (`v_ref` m/s, `l_d` m, bề rộng hành lang m).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Ở `v_ref` = 0,6 m/s, `A*` + làm mượt hoặc `RRT*` + làm mượt với `l_d` = 0,6 m sẽ đạt tỉ lệ tới đích cao nhất và thời gian TB nhỏ hơn bản thô, vì làm mượt giảm độ cong ở góc 45/90 độ còn `l_d` = 0,3 m dễ dao động và `l_d` = 1,0 m dễ cắt góc va chạm vật cản. | Ở `v_ref` = 0,6 m/s trên 5 seed tuning: `astar_smooth` với `l_d` = 0,3 m thắng (tới đích 5/5, thời gian TB 13,10 s; eval 5/5, 11,82 s). `astar` và `astar_smooth` tại `l_d` = 0,6 m và 1,0 m đều bị va chạm 1/5 lượt; `rrtstar_smooth` đạt 5/5 ở cả 3 `l_d` nhưng chậm hơn (13,16 s ở `l_d` = 0,3 m). | Đúng một phần | Đúng ở ý làm mượt rút ngắn thời gian và `l_d` lớn dễ cắt góc va chạm, nhưng sai ở `l_d` tối ưu: `l_d` = 0,3 m không bị dao động quá mức ở `v_ref` = 0,6 m/s mà bám sát đường (CTE rms 0,029 m) nên tránh được va chạm, trong khi `l_d` = 0,6 m trên `astar_smooth` đã cắt góc chạm vật cản (khoảng hở nhỏ nhất -0,002 m). |
| B | Ranh giới giữa tới đích và va chạm sẽ nằm quanh `l_d <= W/2`, vì khi `l_d` lớn hơn nửa bề rộng hành lang, dây cung pure pursuit tới điểm nhìn trước sẽ cắt qua góc tường trong trước khi robot kịp quay. | Trên 5 seed tuning (`v_ref` = 0,6 m/s, đường tâm hành lang): ngưỡng đạt 5/5 nằm ở `l_d <= 0,4 m` (`W = 0,6 m`), `0,6 m` (`W = 0,8 m`), `0,8 m` (`W = 1,0 m`), `1,0 m` (`W = 1,2 m`, `l_d = 1,2 m` còn 1/5), `1,2 m` (`W = 1,4 m`, `l_d = 1,4 m` còn 3/5), `1,4 m` (`W = 1,6 m` đạt 5/5). | Đúng xu hướng, lệch hệ số | Ranh giới đúng là tuyến tính theo `W`, nhưng rộng hơn `W/2`: thực nghiệm cho `l_d ≲ W - 0,2 m` vì robot quay liên tục khi tiến tới góc chứ không đi thẳng theo một dây cung cố định. |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: `117/200` điểm với tới được, sai số FK lớn nhất `3.78e-16 m`. Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2` (với `l1 = 0,4 m`, `l2 = 0,3 m`, tức `0,1 m ≤ r ≤ 0,7 m`): `117`.
- Điểm `(0,5; 0,2)`: có `2` nghiệm IK (vì `r = sqrt(0,5^2 + 0,2^2) = 0,5385 m` nằm trong khoảng `(0,1; 0,7)` m). Với `cos(q2) = (0,29 - 0,16 - 0,09) / (2 * 0,4 * 0,3) = 0,1667`:
  - Nghiệm khuỷu trên (`elbow_up=True`, `q2 <= 0`): `(q1, q2) = (0,9620; -1,4033)` rad.
  - Nghiệm khuỷu dưới (`elbow_up=False`, `q2 >= 0`): `(q1, q2) = (-0,2010; 1,4033)` rad.
- Một vật cản điểm sau khi làm phồng `0,25 m` trên lưới `0,05 m` chiếm: bán kính theo ô `k = 0,25 / 0,05 = 5` ô, tập hợp các ô thỏa `di^2 + dj^2 <= 25` gồm `11 + 2*(9 + 9 + 9 + 7 + 1) = 81` ô. Làm phồng bằng bán kính robot + biên an toàn giúp planner chỉ cần kiểm tra va chạm cho tâm robot như một chất điểm.

## 2. Planner × controller (TN A)

Seed tuning, `v_ref` = 0,6 m/s. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s).

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5/5 · 0 va chạm · 13,49 s | 4/5 · 1 va chạm · 13,35 s | 4/5 · 1 va chạm · 14,30 s | 8,34 ms | 14,41 1/m |
| A* + làm mượt | 5/5 · 0 va chạm · 13,10 s | 4/5 · 1 va chạm · 13,10 s | 4/5 · 1 va chạm · 14,19 s | 14,21 ms | 7,80 1/m |
| RRT* | 5/5 · 0 va chạm · 13,22 s | 5/5 · 0 va chạm · 13,61 s | 4/5 · 1 va chạm · 14,20 s | 423,25 ms | 6,15 1/m |
| RRT* + làm mượt | 5/5 · 0 va chạm · 13,16 s | 5/5 · 0 va chạm · 13,59 s | 5/5 · 0 va chạm · 14,80 s | 405,33 ms | 5,23 1/m |

- Cặp được chọn trên seed tuning: `astar_smooth`, `l_d = 0,3 m` (tại `v_ref = 0,6 m/s`). Trên 5 seed eval: tới đích `5/5`, thời gian TB `11.82` s, CTE rms trung vị `0.015` m, khoảng hở nhỏ nhất `0.048` m (lập kế hoạch trung vị `22,79 ms`, độ cong lớn nhất trung vị `7,40` 1/m).
- Thời gian lập kế hoạch: `A*` nhanh hơn `RRT*` khoảng 30–50 lần (trung vị `8,34 ms` cho `astar` và `14,21 ms` cho `astar_smooth` với `n_expanded` trung vị `1329` ô, so với `423,25 ms` cho `rrtstar` và `405,33 ms` cho `rrtstar_smooth` với `n_nodes` trung vị `978` nút trên `1500` vòng lặp).
- Cơ chế của các lượt va chạm: Khi tăng `l_d` từ `0,3 m` lên `0,6 m` và `1,0 m`, CTE rms trung vị tăng từ `0,029 m` lên `0,065 m` và `0,144 m` (trên `astar_smooth`). Vì lưới chỉ làm phồng biên `0,05 m` ngoài bán kính robot `0,2 m` (`inflate = 0,25 m`), đường A* đi sát biên vùng an toàn với khoảng hở danh định chỉ `0,05 m`. Khi `l_d = 0,6 m` hay `1,0 m`, sai số cắt góc do pure pursuit (`CTE rms = 0,065–0,155 m > 0,05 m`) vượt quá biên dự phòng `0,05 m`, làm khoảng hở nhỏ nhất tụt xuống âm (`-0,002 m` đến `-0,009 m`) và gây va chạm. Ngoài ra, đường A* thô có độ cong đỉnh `14,41 1/m` ở các góc 45°/90°, còn `rrtstar_smooth` có độ cong thấp hơn (`5,23 1/m`) và ít bám sát góc vật cản hơn nên đạt `5/5` ở mọi `l_d`.

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref` = 0,6 m/s. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 m | 5/5 (19,26 s) |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 m | 5/5 (18,94 s) |
| 1,0 | 5 | 5 | 5 | 5 | 0 | 0 | 0 | 0,8 m | 5/5 (18,71 s) |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 1 | 0 | 1,0 m | 5/5 (18,41 s) |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 3 | 1,2 m | 5/5 (18,30 s) |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 m | 5/5 (18,30 s) |

- Quan hệ gần đúng của ranh giới: `l_d ≲ W - 0,2 m` (trên tập giá trị rời rạc cách `0,2 m`). Cụ thể: tại `W = 0,6 m`, `l_d = 0,4 m` đạt 5/5 còn `0,6 m` đạt 0/5; tại `W = 0,8 m`, `0,6 m` đạt 5/5 còn `0,8 m` đạt 0/5; tại `W = 1,0 m`, `0,8 m` đạt 5/5 còn `1,0 m` đạt 0/5; tại `W = 1,2 m`, `1,0 m` đạt 5/5 còn `1,2 m` giảm xuống 1/5; tại `W = 1,4 m`, `1,2 m` đạt 5/5 còn `1,4 m` giảm xuống 3/5.
- Giải thích hình học: Ở góc vuông hành lang, tâm hành lang cách góc tường trong một đoạn `W / 2`. Với bán kính robot `R = 0,2 m`, khoảng hở tối đa từ tâm hành lang tới giới hạn va chạm của tường trong là `d_max = W / 2 - 0,2 m` (ví dụ với `W = 0,8 m`, `d_max = 0,2 m`). Khi pure pursuit đặt điểm nhìn trước ở khoảng cách `l_d` qua bên kia góc, dây cung nối robot với điểm đích tạo một độ lệch vào phía góc trong xấp xỉ `l_d / (2 * sqrt(2))` tại thời điểm đối xứng quanh góc; đặt `l_d / (2 * sqrt(2)) ≈ W / 2 - 0,2` cho ngưỡng tĩnh `l_d ≈ 1,41 * (W - 0,4)`, và kết hợp với bán kính quay bị giới hạn bởi `W_MAX = 2 rad/s` (tạo bán kính quay tối thiểu `v / W_MAX = 0,3 m` ở `v = 0,6 m/s`) làm ranh giới dịch về `l_d ≲ W - 0,2 m`.
- Khi nào quan hệ này có thể sai, và kiểm thế nào: Quan hệ sẽ dịch xuống (an toàn ở `l_d` nhỏ hơn) nếu tăng tốc độ `v_ref` (ví dụ `0,8 m/s` làm bán kính quay tối thiểu tăng và giới hạn gia tốc góc `A_W = 6 rad/s^2` khiến robot rẽ trễ hơn), hoặc khi góc hành lang gắt hơn (`> 110°`), hoặc khi dùng đường A* thay cho đường tâm hành lang. Cách kiểm: chạy lại `phase` với `v_ref = 0,8 m/s` hoặc dùng cờ `--astar` để đối chiếu ranh giới dịch chuyển.
- `l_d` chọn tăng hay giảm theo `W`, vì sao quy tắc `choose` cho kết quả đó: `l_d` được chọn tăng dần theo `W` (từ `0,4 m` ở `W = 0,6 m` lên `1,2 m` ở `W = 1,4–1,6 m`). Vì quy tắc `choose` ưu tiên tỉ lệ tới đích cao nhất trước (các giá trị `l_d` nhỏ hơn ranh giới đều đạt `5/5`), sau đó mới chọn thời gian TB nhỏ nhất — mà `l_d` lớn hơn giúp robot cắt nhẹ qua góc, rút ngắn quãng đường chạy và tránh bị chậm do quay gấp (`18,30 s` ở `l_d = 1,2 m` so với `20,0 s` ở `l_d = 0,2 m`), nên `choose` luôn chọn giá trị `l_d` lớn nhất còn an toàn (ngoại trừ `W = 1,6 m` chọn `1,2 m` vì bằng thời gian với `1,4 m` nhưng `l_d = 1,2 m` nhanh hơn `17,54 s < 17,71 s` trên tuning).

## 4. Giới hạn

1. Kết quả chỉ là mô phỏng 2D bằng numpy với robot tròn (`R = 0,2 m`), bản đồ tĩnh, không có động lực học trượt bánh xe hay vật cản động.
2. Thí nghiệm A và B chỉ khảo sát tại một tốc độ tham chiếu `v_ref = 0,6 m/s` (nhỏ hơn `V_MAX = 0,8 m/s`), chưa kiểm tra ảnh hưởng của tốc độ cao hơn lên ranh giới cắt góc.
3. Trong `matrix` và `phase`, planner dùng bản đồ đã biết hoàn toàn và không lập lại kế hoạch giữa chừng; hiệu năng thực tế khi cảm biến bị che khuất chỉ được khảo sát sơ bộ ở phần bonus.

Thảo luận diffusion planner: Ngay cả khi thay A*/RRT* bằng một diffusion planner sinh chuỗi waypoint, kết quả TN B (ranh giới `l_d` theo bề rộng hành lang `W` khi bám đường tâm) vẫn đúng vì TN B chỉ đo hình học cắt góc của controller pure pursuit. Ngược lại, kết quả TN A có thể thay đổi vì quỹ đạo của diffusion planner thường trơn hơn A* và giữ khoảng cách tự nhiên hơn với vật cản (tuỳ dữ liệu huấn luyện), làm giảm độ cong đỉnh và tỉ lệ va chạm ở `l_d = 0,6 m`, nhưng vẫn có nguy cơ không tìm được đường hợp lệ nếu gặp bố cục phòng ngoài phân phối.

## 5. Bonus

- Bản đồ tự dựng + lập lại kế hoạch (`navigate_replan`, `l_d = 0,6 m`, `v_ref = 0,6 m/s`, 5 seed tuning): đạt `5/5` tới đích ở cả 4 mức nhiễu LiDAR: `0 m` (`13,71 s`, `min_clearance = 0,013 m`), `0,02 m` (`13,70 s`, `0,027 m`), `0,05 m` (`13,70 s`, `0,038 m`) và `0,1 m` (`13,73 s`, `0,040 m`). So với TN A ở cùng `l_d = 0,6 m` và `v_ref = 0,6 m/s` (nơi `astar` trên bản đồ tĩnh chỉ đạt `4/5` và có 1 va chạm), việc quét LiDAR và lập lại kế hoạch mỗi giây giúp robot cập nhật chướng ngại vật cận cảnh và đạt `5/5`.
- Phân tích một lượt sát ngưỡng va chạm (vì cả 20 lượt ở 4 mức nhiễu đều `goal`, không có lượt hỏng): ở `seed = 7153277141386198789`, `noise_std = 0,0 m`, `status = goal`, `n_replans = 16`, `map_hits = 629`, `min_clearance = 0,0133 m`. Nguyên nhân khoảng hở tụt sát `0,013 m` là do robot dùng `l_d = 0,6 m` trên đường A* làm phồng `0,25 m` (biên dự phòng `0,05 m`), nên khi đi qua góc hẹp bị pure pursuit cắt nhẹ vào vùng biên an toàn trước khi chu kỳ `replan_every = 1,0 s` tiếp theo kịp điều chỉnh.
- Ranh giới với đường A* (`phase --astar`, `v_ref = 0,6 m/s`): ranh giới dịch mạnh về phía `l_d` nhỏ hơn so với bám tâm hành lang ở mục 3: tại `W = 0,6 m` chỉ `l_d = 0,2 m` đạt `5/5` (`0,4 m` tụt còn `2/5`); tại `W = 0,8–1,2 m` chỉ `l_d = 0,2 m` đạt `5/5` (`0,4 m` đạt `3–4/5`, `0,6 m` gần như hỏng hết); ngay cả ở `W = 1,4–1,6 m`, `l_d >= 1,0 m` đều `0/5`. Nguyên nhân là A* chọn đường ngắn nhất ôm sát biên lưới làm phồng (`0,25 m` cách tường) thay vì đi giữa hành lang, khiến quỹ đạo đã ở sát góc trong nên chỉ cần `l_d` trung bình cũng cắt vào tường.
- Biểu đồ minh hoạ từ `results/*.csv`: tạo bằng `src/robot/figures/plot.py`, lưu tại `src/robot/figures/phase_heatmap.png` và `src/robot/figures/matrix_summary.png`.

## Ghi nhận hỗ trợ

Sử dụng công cụ AI hỗ trợ viết mã TODO trong `solution.py`, viết script vẽ biểu đồ `figures/plot.py` và tổng hợp số liệu báo cáo từ `results.json`.


# Nhánh phụ: AV

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | Bán kính quay nhỏ nhất của xe khoảng L/tan(0.55) ~ 4.56 m (độ cong 0.22 1/m), nên A* làm phồng + bo tròn bán kính 3 m sẽ giúp xe hoàn thành cả 3 bãi đỗ với độ cong dưới 0.40 1/m. | Cả 3/3 seed đỗ xe đều hợp lệ, tới đích, không va chạm, với độ cong lớn nhất `0,334`, `0,333` và `0,368` 1/m (`<= 0,40 1/m`). | Đúng | Bo tròn `fillet` bán kính `3 m` (độ cong `~0,33 1/m`) nằm trong giới hạn quay của xe (`0,219 1/m` ở `δ_max = 0,55 rad` trên cung 1 m) và `resample` 0,25 m giúp bộ bám đường đi đúng quỹ đạo. |
| A | Ở tốc độ cao (23-30 m/s) và trễ >= 0.2 s, Stanley sẽ mất ổn định và hỏng trước pure pursuit vì Stanley đo sai số ở trục trước nhạy hơn mà không có look-ahead. | `stanley` trượt khỏi đường (`off_road`) ngay từ trễ `0,2 s` ở `23 m/s` (`CTE rms = 0,389 m`, `jerk_max_settled = 533,2 m/s³`) và `30 m/s` (`CTE rms = 0,425 m`), trong khi `pure_pursuit` vẫn hoàn thành ở `0,2 s` (`CTE rms = 0,023–0,027 m`) và chỉ hỏng ở `0,3 s`. | Đúng | `pure_pursuit` dùng điểm nhìn trước `l_d = max(4, 0,5 v)` (tương ứng `11,5 m` ở `23 m/s`, `15 m` ở `30 m/s`), đóng vai trò bộ lọc thông thấp giúp chịu được trễ `0,2 s`, còn `stanley` phản hồi trực tiếp ở trục trước nên mất ổn định pha sớm hơn. |
| B | Tham số k_lat = 1.5 và k_soft = 2.0 se can bang tot nhat o tre 0.1 s; khi tre tang len 0.2-0.3 s, CTE rms tang manh va xe de mat on dinh khi doi lan. | Trên seed tuning ở trễ `0,1 s`, `choose` chọn `k_lat = 2,5`, `k_soft = 1,0` (`4/4` hoàn thành, `CTE rms = 0,243 m`). Trên seed eval, xe hoàn thành `4/4` ở `0,0 s` và `0,1 s`, nhưng hỏng `0/4` ở `0,2 s` và `0,3 s` (`CTE rms = 1,034 m` và `1,011 m`). | Đúng một phần | Đúng ở chỗ hệ mất ổn định ở trễ `0,2–0,3 s`, nhưng trên tuning `k_lat = 2,5, k_soft = 1,0` đạt `CTE rms` thấp nhất ở trễ `0,1 s` (`0,243 m < 0,247 m`). |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0,55 rad`, trục cơ sở `2,8 m`: `R = 2,8 / tan(0,55) = 4,57 m`, tức độ cong `1 / R = 0,219 1/m`.
- So với bán kính fillet `3 m` của `plan_parking` và giới hạn độ cong `0,40 1/m` của bãi đỗ: độ cong lý thuyết của cung tròn `1 / 3 = 0,333 1/m` nhỏ hơn ngưỡng `0,40 1/m` (đo trên dây cung 1 m), và phù hợp với giới hạn vật lý của xe.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| 14754216105067887453 | True | 0,334 | 32,01 | True |
| 6581542871227728450 | True | 0,333 | 39,76 | True |
| 15875233947005602233 | True | 0,368 | 44,31 | True |

Nhận xét: Cả `3/3` bãi đỗ đều đạt `valid=True`, `reached=True` và không va chạm; độ cong lớn nhất dao động `0,333–0,368 1/m` (đều `<= 0,40 1/m`), chiều dài đường đi `32,0–44,3 m`. Việc làm phồng lưới `margin_cells + 1` kết hợp cắt tắt kiểm tra thân xe giúp đường đi ngắn và giữ khoảng hở an toàn khi rẽ vào ô đỗ.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, seed tuning đầu tiên.

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok / 0,015 | ok / 0,015 | ok / 0,015 | off_road / 0,378 |
| pure pursuit | 23 | ok / 0,023 | ok / 0,023 | ok / 0,023 | off_road / 0,443 |
| pure pursuit | 30 | ok / 0,029 | ok / 0,028 | ok / 0,027 | off_road / 0,473 |
| Stanley | 15 | ok / 0,057 | ok / 0,057 | ok / 0,058 | off_road / 0,300 |
| Stanley | 23 | ok / 0,083 | ok / 0,083 | off_road / 0,389 | off_road / 0,322 |
| Stanley | 30 | ok / 0,099 | ok / 0,099 | off_road / 0,425 | off_road / 0,324 |

- Luật hỏng trước: `stanley`, ở tốc độ `23 m/s` và `30 m/s`, tại mức trễ `τ = 0,2 s` (`off_road`, `CTE rms = 0,389 m` và `0,425 m`).
- Cơ chế: Quãng xe đi trong thời gian trễ ở `23 m/s`, `τ = 0,2 s` là `v · τ = 23 × 0,2 = 4,6 m` (ở `30 m/s`, `τ = 0,2 s` là `6,0 m`). Khoảng nhìn trước của pure pursuit `l_d = max(4, 0,5 v)` = `11,5 m` ở `23 m/s` (`15,0 m` ở `30 m/s`), lớn hơn quãng trễ `4,6 m` nên vẫn ổn định pha; ngược lại Stanley đo sai số ngay ở trục trước (`0 m` nhìn trước) và chỉnh theo góc sai hướng tức thời nên trễ pha lớn hơn `π/2` gây dao động tăng dần và văng khỏi đường.
- Độ êm: so bằng `jerk_max_settled`, không bằng `jerk_max`, vì ở giây đầu tiên hàng đợi trễ chưa có lệnh nên xe trôi tự do rồi nhận bước nhảy lệnh đầu tiên làm `jerk_max` tăng vọt nhân tạo ở mọi controller.

## 3. Controller cao tốc (TN B)

- Tham số chọn trên seed tuning ở trễ `0,1 s`: `k_lat = 2,5`, `k_soft = 1,0`. Lý do (theo `tune.csv`): cả 9 cấu hình đều hoàn thành `4/4` ở trễ `0,1 s`, và cặp `(2,5; 1,0)` đạt `CTE rms` trung vị thấp nhất (`0,243 m`).
- Seed eval ở trễ `0 s` (trung vị 4 seed):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | Đạt |
| CTE rms (m) | 0,243 | ≤ 0,30 | Đạt |
| `jerk_max_settled` (m/s³) | 8,98 | ≤ 8 | Chưa đạt |
| Gia tốc ngang lớn nhất (m/s²) | 1,26 | ≤ 3,0 | Đạt |
| Thời gian hoàn thành (s) | 51,68 | | |

- Ở trễ `0,1 / 0,2 / 0,3 s`: tại `τ = 0,1 s` hoàn thành `4/4` (`CTE rms = 0,243 m`); tại `τ = 0,2 s` và `0,3 s` đều hoàn thành `0/4` (`CTE rms = 1,034 m` và `1,011 m`, `lat_acc_max > 100 m/s²`). Vì controller dùng Stanley với hệ số cao `k_lat = 2,5`, nên khi trễ đạt `0,2 s`, vòng điều khiển mất ổn định pha như đã giải thích ở mục 2.

## 4. So sánh hai nhánh (Robot vs AV)

Ở cả hai nhánh, sai số bám đường (`CTE rms`) phụ thuộc mạnh vào tương quan giữa hình học/độ trễ điều khiển và tốc độ:
- Ở nhánh **Robot** (`v_ref = 0,6 m/s`), khi tăng khoảng nhìn trước `l_d` từ `0,3 m` lên `0,6 m` và `1,0 m` trên `astar_smooth` (TN A, tuning), `CTE rms` trung vị tăng đều từ `0,029 m` lên `0,065 m` và `0,144 m` do hiệu ứng cắt góc; tương tự ở TN B (`v_ref = 0,6 m/s`), với bề rộng hành lang `W = 1,0 m`, `l_d = 0,8 m` đạt `5/5` (`CTE rms` eval `0,091 m`) nhưng `l_d >= 1,0 m` va chạm `0/5`.
- Ở nhánh **AV** (cao tốc `23 m/s`), `pure_pursuit` giữ `CTE rms = 0,023 m` rất ổn định khi trễ tăng từ `0 s` đến `0,2 s` (nhờ `l_d = 11,5 m`), chỉ mất ổn định ở `τ = 0,3 s` (`CTE rms = 0,443 m`); trong khi `Controller` dùng Stanley (`k_lat = 2,5, k_soft = 1,0`) giữ `CTE rms = 0,243 m` ở `τ = 0–0,1 s` nhưng tăng vọt lên `1,034 m` và hỏng `0/4` ở `τ = 0,2 s` (và được `safety_filter` cứu về `4/4` với `CTE rms = 0,261 m`). Như vậy, nhìn trước (`l_d`) nhỏ giúp giảm cắt góc và giữ `CTE rms` thấp trong không gian hẹp (Robot), nhưng ở tốc độ cao có trễ actuator (AV), nhìn trước đủ lớn hoặc bù trễ lại cần thiết để giữ ổn định pha.
