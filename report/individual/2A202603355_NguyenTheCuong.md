# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Nguyễn Thế Cường
- MSSV: 2A202603355
- Repo: [Fork GitHub](https://github.com/Chill2004/K5-L3-Track4-DAY25-NguyenTheCuong-2A202603355-AV)

Số đo lấy từ `src/av/results.json` và `src/av/results/*.csv`. Tất cả kết quả được đo trong mô phỏng.

## 0. Dự đoán so với kết quả

| TN | Dự đoán ghi trong results.json | Đối chiếu số đo |
|---|---|---|
| C | Mình dự đoán ít nhất 2/3 bãi có đường hợp lệ và xe tới đích không va chạm. Làm phồng vật cản giúp A* giữ khoảng hở, nhưng có thể làm mất lối qua khe hẹp. Bán kính quay trục sau ở góc lái tối đa khoảng 4,57 m, nên nếu cung bo bị thu xuống gần 3 m thì xe có thể cắt góc hoặc bám lệch khi vào ô. | Đúng về số bãi. Hai đường thành công có độ cong cực đại 0,219 và 0,217 1/m. Seed còn lại không có đường hợp lệ. Kết quả chưa xác định đoạn đường nào làm planner thất bại. |
| A | Mình dự đoán ở tốc độ đặt 30 m/s và trễ 0,3 s, Stanley có CTE RMS cao hơn pure pursuit và dễ mất ổn định trước. Nếu xe đang chạy 30 m/s thì trong 0,3 s nó đi được 9 m. Pure pursuit nhìn trước 15 m ở tốc độ đó, còn Stanley đo sai số tại trục trước, cách tâm xe 1,4 m. Khi lệnh đến muộn, Stanley dễ tiếp tục sửa theo sai số cũ dù xe đã đi qua vị trí đo. Ở cùng tốc độ đặt và mức trễ, mình dự đoán MPC có bù trễ cho CTE RMS thấp hơn MPC không bù vì nó dự đoán trạng thái lúc lệnh bắt đầu có tác dụng. | Đúng một phần. Ở tốc độ đặt 30 m/s, Stanley rời đường từ 0,2 s và pure pursuit rời đường từ 0,3 s. Tại 0,3 s, CTE RMS của Stanley thấp hơn dự đoán tương đối: 0,369 m so với 0,500 m của pure pursuit. Cả hai dừng sớm, nên số RMS được tính trên các quãng chạy khác nhau. MPC có bù đạt 0,031 m và hoàn thành ở cùng điều kiện. |
| B | Mình dự đoán với tốc độ đặt 23 m/s, controller chọn ở trễ 0,1 s sẽ hoàn thành 4/4 seed eval ở trễ 0 s. CTE RMS trung vị ở trễ 0,2 và 0,3 s có thể tăng so với trễ 0,1 s vì ở 23 m/s xe đi thêm tương ứng 4,6 và 6,9 m trước khi lệnh có tác dụng, làm lệnh lái lệch pha với quỹ đạo đổi làn. Trong các lượt có can thiệp phanh do TTC thấp, mình dự đoán safety filter có thể tăng khoảng cách nhỏ nhất với xe trước nhưng cũng làm jerk_max_settled tăng vì lệnh phanh thay đổi nhanh. | Đúng về 4/4 lượt hoàn thành ở 23 m/s và trễ 0 s. CTE RMS trung vị chỉ tăng so với mốc 0,1 s ở trễ 0,3 s. Ở 0,2 s, safety filter tăng jerk trung vị và khoảng cách nhỏ nhất trung vị giảm nhẹ. |

## 1. Động học và đỗ xe (TN C)

Bán kính quay trục sau tại góc lái lớn nhất là `R = L / tan(δ_max) = 2,8 / tan(0,55) ≈ 4,57 m`, tương ứng độ cong khoảng **0,219 1/m**. Cung bán kính 3 m có độ cong khoảng 0,333 1/m, nằm trong ngưỡng kiểm hình học 0,40 1/m nhưng đòi hỏi xe quay gắt hơn giới hạn danh định. Planner ưu tiên bán kính 4,6 m khi có chỗ và thử bán kính nhỏ hơn khi cần.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích | Va chạm |
|---|---|---:|---:|---|---|
| 2389253211656714279 | Có | 0,219 | 41,973 | Có | Không |
| 8965042223006194219 | Không | — | — | Không | — |
| 7462725323705597150 | Có | 0,217 | 33,251 | Có | Không |

Ở tốc độ đặt 1,5 m/s, hai lượt thành công mất 28,0 s và 22,2 s. Seed còn lại không có đường hợp lệ để đưa vào bộ bám.

## 2. Trễ actuator (TN A)

Mỗi ô ghi trạng thái hoàn thành và CTE RMS (m). Điều kiện là đường trống, seed tuning đầu tiên.

| Luật | Tốc độ đặt (m/s) | 0 s | 0,1 s | 0,2 s | 0,3 s |
|---|---:|---|---|---|---|
| Pure pursuit | 15 | Có / 0,015 | Có / 0,015 | Có / 0,015 | Rời đường / 0,378 |
| Pure pursuit | 23 | Có / 0,023 | Có / 0,023 | Có / 0,023 | Rời đường / 0,443 |
| Pure pursuit | 30 | Có / 0,029 | Có / 0,027 | Có / 0,027 | Rời đường / 0,500 |
| Stanley | 15 | Có / 0,004 | Có / 0,004 | Có / 0,006 | Rời đường / 0,355 |
| Stanley | 23 | Có / 0,004 | Có / 0,005 | Rời đường / 0,297 | Rời đường / 0,334 |
| Stanley | 30 | Có / 0,004 | Có / 0,005 | Rời đường / 0,334 | Rời đường / 0,369 |

Ở 23 và 30 m/s, Stanley rời đường từ 0,2 s trong khi pure pursuit vẫn hoàn thành ở mức trễ đó. Ở 15 m/s, cả hai bắt đầu rời đường tại 0,3 s. Lấy 30 m/s làm ví dụ, trễ 0,2 s tương ứng quãng đi 6 m. Pure pursuit nhìn trước `max(4, 0,5 × 30) = 15 m`, còn Stanley lấy điểm đo ở trục trước, cách tâm xe 1,4 m. Khi xe đi thêm 6 m trước lúc lệnh được áp dụng, sai số ngang và sai số hướng có thể đã đổi đáng kể. Phản hồi cũ có thể bẻ lái quá mức và gây dao động. Phép tính dùng tốc độ đặt, còn vận tốc tức thời thay đổi khi vào cua.

Trễ được mô phỏng bằng hàng đợi FIFO của lab. Các bước đầu hàng đợi phát lệnh chạy trớn, rồi gia tốc thay đổi khi lệnh đầu tiên tới. Vì vậy dùng `jerk_max_settled`, bỏ 1 s đầu, để so độ êm. Ở 30 m/s và trễ 0,2 s, pure pursuit đạt 8,7 m/s³ còn Stanley đạt 457,9 m/s³ trong lượt rời đường.

## 3. Controller cao tốc (TN B)

Tuning dùng 4 seed ở trễ 0,1 s và tốc độ đặt 23 m/s. Cả 9 cặp tham số hoàn thành 4/4 lượt. Các trung vị CTE RMS đều hiển thị thành 0,239 m ở ba chữ số thập phân. Theo giá trị đầy đủ, `tune` chọn **`k_lat = 0.8`, `k_soft = 4.0`**. Nhật ký có một lượt tuning trước eval.

| Chỉ số ở 23 m/s, trễ 0 s | Kết quả trên 4 seed eval | Ngưỡng | Đạt |
|---|---:|---:|---|
| Hoàn thành | 4/4 | 4/4 | Có |
| CTE RMS trung vị (m) | 0,240 | ≤ 0,30 | Có |
| Jerk cực đại sau 1 s, trung vị (m/s³) | 6,152 | ≤ 8 | Có |
| Gia tốc ngang cực đại, trung vị (m/s²) | 1,116 | ≤ 3,0 | Có |
| Thời gian hoàn thành trung vị (s) | 51,800 | — | — |

| Trễ ở 23 m/s (s) | Hoàn thành | Tiến độ | CTE RMS trung vị (m) | Jerk sau 1 s, trung vị (m/s³) | Gia tốc ngang cực đại, trung vị (m/s²) |
|---:|---:|---:|---:|---:|---:|
| 0,1 | 4/4 | 100% | 0,308 | 6,2 | 1,14 |
| 0,2 | 4/4 | 100% | 0,253 | 31,7 | 3,11 |
| 0,3 | 4/4 | 100% | 0,364 | 55,7 | 3,25 |

Ở 23 m/s, trễ 0,2 s và 0,3 s tương ứng khoảng 4,6 m và 6,9 m xe di chuyển trước khi lệnh tác dụng. Điều này có thể làm lệnh cập nhật theo vị trí cũ khi bám quỹ đạo đổi làn. Jerk và gia tốc ngang tăng ở cả hai mức trễ này so với 0,1 s. CTE RMS không tăng đều theo trễ. Metric đo tới làn gần nhất trong toàn bộ lượt, nên quỹ đạo đổi làn và thời gian ở từng đoạn đều ảnh hưởng đến RMS.

## 4. Giới hạn

1. Kết quả chỉ áp dụng cho mô phỏng mô hình xe đạp và hàng đợi trễ cố định. Chưa đo xe thật, độ bám lốp hay actuator có độ trễ thay đổi.
2. TN A chỉ dùng một seed đường và tắt giao thông. Các ngưỡng rời đường có thể đổi trên đường có bán kính cong hoặc điều kiện giao thông khác.
3. TN B dùng 4 seed eval ở mỗi mức trễ. Trung vị mô tả nhóm seed này và có thể che các đỉnh sai số hoặc jerk ngắn.

**Diffusion planner.** Nếu chỉ thay bộ lập kế hoạch bằng diffusion planner và giữ nguyên đường tham chiếu, controller và hàng đợi, giao thức TN A vẫn đo cùng bài toán bám làn. Nếu planner mới sinh quỹ đạo có độ cong hoặc khoảng dự báo khác, thứ hạng có thể đổi và cần đo lại. Controller vẫn phải bám quỹ đạo qua actuator có trễ.

## 5. Bonus

### MPC

Ở tốc độ đặt 30 m/s và trễ 0,2 s, MPC có bù trễ và pure pursuit cùng hoàn thành với CTE RMS lần lượt **0,026 m** và **0,027 m**. MPC không bù và Stanley rời đường với **0,446 m** và **0,334 m**. Ở 30 m/s và trễ 0,3 s, MPC có bù hoàn thành với **0,031 m**, còn MPC không bù, pure pursuit và Stanley đều rời đường, lần lượt có CTE RMS **0,383 m**, **0,500 m** và **0,369 m**. Phần bù dùng các lệnh đã gửi để dự báo trạng thái khi lệnh mới bắt đầu có tác dụng. Ở 30 m/s và trễ 0,1 s, cả hai MPC hoàn thành, nhưng bản có bù có CTE RMS **0,021 m**, cao hơn bản không bù **0,017 m**.

### Safety filter

Trung vị trên 4 seed eval ở tốc độ đặt 23 m/s, theo từng cấu hình. Cả hai cấu hình hoàn thành 4/4 ở mọi mức trễ.

| Trễ (s) | CTE RMS gốc / filter (m) | Jerk sau 1 s gốc / filter (m/s³) | Khoảng cách nhỏ nhất gốc / filter (m) |
|---:|---:|---:|---:|
| 0,0 | 0,240 / 0,240 | 6,2 / 6,2 | 1,500 / 1,500 |
| 0,1 | 0,308 / 0,308 | 6,2 / 6,4 | 1,476 / 1,476 |
| 0,2 | 0,253 / 0,306 | 31,7 / 63,1 | 1,400 / 1,397 |
| 0,3 | 0,364 / 0,364 | 55,7 / 71,6 | 1,400 / 1,398 |

Ở 23 m/s và trễ 0,2 s, filter có 2 bước can thiệp phanh theo bộ đếm của lab. CTE RMS và jerk trung vị tăng, còn khoảng cách nhỏ nhất trung vị giảm khoảng 0,003 m. Kết quả này không ủng hộ dự đoán rằng can thiệp sẽ làm tăng khoảng cách nhỏ nhất trung vị. Filter giới hạn lệnh trước khi qua hàng đợi, nên trạng thái khi xe nhận lệnh có thể khác trạng thái lúc kiểm tra.

### Biểu đồ

Biểu đồ sinh từ `results/delay_sweep.csv`. Dấu × đánh dấu lượt chưa hoàn thành.

![CTE RMS theo trễ actuator ở ba tốc độ đặt](../../src/av/figures/delay_cte.png)

## Ghi nhận hỗ trợ

Dùng ChatGPT/Codex để triển khai các TODO AV, MPC, safety filter và script vẽ biểu đồ, soạn dự đoán trước khi chạy và tổng hợp báo cáo từ số liệu mô phỏng. Các thí nghiệm và bộ kiểm được chạy trong PowerShell với MSSV 2A202603355.
