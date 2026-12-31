# PAI-001 · Booster T2 Simulation Lab

Phòng lab MuJoCo cho Booster T2 31 DOF. Bản 0.1.0 dùng Python 3.12 x64 và PyTorch CPU. Mục tiêu là tái lập thí nghiệm cục bộ. Repo chưa triển khai AI Application System hay kết nối robot thật.

## Khởi động trên Windows

Giải nén vào C:\PAI để có hai thư mục ngang cấp. Giữ nguyên booster-t2-simulation nếu đang dùng bộ script cũ. Mở PowerShell tại thư mục mới.

```powershell
Set-Location C:\PAI\pai-t2-lab
.\setup.cmd
```

Chờ dòng OK có 31 actuators và 4 cameras. Nếu lệnh báo lỗi, dừng ở đó và xem phần xử lý lỗi. Lần đầu cần mạng để cài thư viện Python, cần dung lượng cho một môi trường riêng. Không cần CUDA, ROS, quyền admin hay kích hoạt venv. Có thể dùng setup.ps1 nếu máy cho chạy script PowerShell.

```powershell
.\lab.cmd smoke
.\lab.cmd walk
```

| Lệnh | Tác dụng |
|---|---|
| .\lab.cmd doctor | Kiểm tra file vendor, nhập PyTorch, nạp XML và đếm actuator, camera |
| .\lab.cmd pov | Góc ngoài và đầu, tư thế tay duỗi ban đầu |
| .\lab.cmd cameras | 5 góc nhìn và 2 bản đồ độ sâu |
| .\lab.cmd smoke | Thử đi 9 giây mô phỏng không mở cửa sổ, ghi JSON |
| .\lab.cmd walk | Thử tự động, sau đó chuyển sang điều khiển tay |

Camera dùng phím mũi tên để quay đầu, A/D để duỗi/gập khuỷu, R để đặt lại. Bài đi bộ dùng W/S để tiến/lùi, A/D để xoay sau 9 giây mô phỏng. Thả phím để gửi vận tốc 0. R chạy lại từ đầu, Esc thoát. Chọn cửa sổ trước khi bấm phím.

## T2 tích hợp trên cùng một sàn mô phỏng

Sau khi cài lab, chạy các lệnh sau từ thư mục repo. Lệnh đầu chỉ cần chạy một lần cho bộ JZ. Nếu đã cài, lệnh này kiểm tra lại các file.

```powershell
.\.venv\Scripts\python.exe -m tools.setup_gripper
.\lab.cmd integrated --test
.\lab.cmd integrated
```

Trên Linux dùng `.venv/bin/python -m tools.setup_gripper` và `.venv/bin/python -m pai_lab integrated`. Thêm `--test` để kiểm tra không cần cửa sổ.

**Lần đầu, nhấn G để tập lấy chai từng bước.** Robot đặt lại cảnh, đi đến bàn theo đường mẫu rồi chuyển sang góc cận cảnh. Mô phỏng dừng ở mỗi bước, bạn có thể quan sát bao lâu tùy ý. Chỉ nhấn Enter khi thấy lời nhắc.

| Lời nhắc | Nhấn Enter để |
|---|---|
| Enter: close fingers | Khép hai ngón kẹp |
| Grip OK - Enter: lift | Nâng chai sau khi hai ngón đều tiếp xúc |
| Lift OK - Enter: release | Mở kẹp để thả chai |

Nếu có thông báo “missed”, nhấn G để chạy lại hoặc R để về điều khiển tay. Chế độ này chia bài mẫu thành từng đoạn, chưa tự tìm chai ở vị trí khác. Enter trong lúc robot đang di chuyển không chuyển bước.

Nhấn **T** để đặt lại cảnh và chạy bài thử 13,2 giây mô phỏng. T2 đi tới bàn, đưa tay phải ra, kẹp, nâng rồi mở kẹp để thả chai. Dùng **3** khi muốn xem hai ngón tay. Sau khi kết thúc, robot trở lại điều khiển thủ công. **R** ngắt bài thử và đặt lại cảnh để tự điều khiển từ đầu.

| Phím | Tác dụng |
|---|---|
| 1 / 2 / 3 | Toàn cảnh và cảm biến / 4 camera và 2 bản đồ độ sâu / cận cảnh tay phải và cảm biến |
| Page Up / Page Down | Chuyển nhóm khớp khi bảng cảm biến hiện |
| W / S, A / D | Tiến / lùi, xoay trái / phải |
| Mũi tên | Quay và cúi / ngẩng đầu |
| E / Q | Tăng / giảm mức đưa tay phải về tư thế kẹp |
| U / J | Nâng / hạ cẳng tay khi đã đưa tay ra |
| C / O | Đóng / mở kẹp phải |
| Space, Esc | Tạm dừng hoặc tiếp tục, thoát |

Trong bài mẫu và chế độ hướng dẫn, các phím điều khiển khớp và di chuyển thủ công tạm khóa. Nếu robot ngã, nhấn R. Tốc độ hiển thị phụ thuộc máy.

### Phạm vi kiểm chứng

- Một thân robot tự do, 43 actuator, 4 camera ảo và chai 250 g trong cùng cảnh vật lý. Bộ điều khiển Booster nhận 31 khớp theo tên. 12 khớp ngón tay được điều khiển riêng. Kẹp trái giữ mở. Cánh tay phải dùng tư thế định sẵn, không có điều khiển từng khớp từ bàn phím.
- Bài thử dùng vị trí ban đầu và thời điểm ra lệnh đã chỉnh cho cảnh mẫu. Robot có thể lệch đường hoặc làm đổ chai khi đổi cấu hình. Chưa có nhận diện, định vị mục tiêu, tự lập kế hoạch hoặc hiệu chuẩn robot thật.
- Điều kiện kiểm thử của lab gồm độ dời X trên 1,5 m, thân cao trên 0,8 m, hai ngón tiếp xúc chai trong ít nhất 35/45 mẫu khi giữ chai cao hơn 8 cm và không chạm bàn, sau đó thân chai tiếp xúc lại mặt bàn. Đây là phép thử hồi quy cho cảnh cố định.

## Dùng lại tài nguyên

- setup tạo .venv riêng và cài package ở chế độ editable. Có thể sửa module rồi chạy lại ngay.
- tools/setup.py tìm booster_assets và booster_deploy hoặc t2_vendor_7bb1462e trong thư mục lab cũ. Chỉ sao chép file cần thiết đã đối chiếu SHA-256. Khi thiếu bản phù hợp, setup lấy archive đúng commit từ GitHub và xác minh từng file trước khi đưa vào vendor.
- Nếu lab cũ ở nơi khác, dùng ` .\setup.cmd --legacy "D:\Research\booster-t2-simulation" `. Thư mục cũ luôn chỉ đọc.
- Sau lần cài đầu, các lệnh lab chạy offline. Không cần chạy setup mỗi lần. Dùng ` .\setup.cmd --offline ` để kiểm tra môi trường đã cài và dùng lại file cục bộ. Tuỳ chọn này không tạo bộ thư viện Python offline cho máy mới.
- Không commit .venv, vendor, log hoặc weights. Bản model duy nhất trong repo sau setup nằm ở vendor/booster_deploy/tasks/locomotion/robots/t2/models/t2_walk.pt. Giữ nguyên vị trí mà controller gốc sử dụng.
- Phiên bản và checksum nằm trong vendor.lock.json. Nguồn [Booster Assets](https://github.com/BoosterRobotics/booster_assets/tree/12a97516f57469078707afb587a5f84c1cb110d1) và [Booster Deploy](https://github.com/BoosterRobotics/booster_deploy/tree/7bb1462e2ac742eba5c01659b815e2e99fbe617f). Giấy phép từng nguồn được giữ ở vendor tương ứng. Gói ZIP không kèm mã nguồn hay weights bên thứ ba.

## Bắt đầu một experiment

Trong IDE chọn interpreter .venv\Scripts\python.exe. Tạo experiments/stand.py với ví dụ sau.

```python
from pai_lab.locomotion import Locomotion

def main():
    robot = Locomotion()
    robot.stand()
    for _ in range(round(2 / robot.dt)):
        robot.step()
    print(robot.data.time, robot.data.qpos[2])

if __name__ == "__main__":
    main()
```

Chạy ` .\.venv\Scripts\python.exe -m experiments.stand `. Mỗi step cập nhật trạng thái, gọi policy và tiến một chu kỳ điều khiển 20 ms mô phỏng. walk(speed=0.5, yaw=0.0) đặt vận tốc mục tiêu theo m/s và rad/s. stop() đặt vận tốc 0, cần tiếp tục step để quan sát khi robot chậm dần.

| Thành phần | Trách nhiệm |
|---|---|
| pai_lab/camera.py | Gắn camera, đổi tư thế, xử lý depth và hiển thị |
| pai_lab/environment.py | Bàn và chai nước để quan sát |
| pai_lab/locomotion.py | Adapter cho policy và controller của Booster |
| pai_lab/viewer.py | Quản lý cửa sổ GLFW và tài nguyên OpenGL |
| experiments/ | Kịch bản và điều khiển người dùng |
| tools/ | Cài đặt và kiểm tra render |
| tests/ | Kiểm tra tính toàn vẹn, camera, vận động và khả năng lặp lại |

Giữ phần tải thư viện ở tools. Đặt mã dùng chung trong pai_lab và tạo kịch bản riêng trong experiments. Sau khi thiết kế được duyệt có thể thêm package ứng dụng riêng. Các API hiện tại chỉ phục vụ lab.

## Kiểm chứng

```powershell
.\.venv\Scripts\python.exe -m unittest -v
.\.venv\Scripts\python.exe -m tools.render_check
```

Smoke chạy trên sàn phẳng. Trong 2 giây đầu robot đứng, sau đó nhận lệnh 0,5 m/s trong 4 giây và vận tốc 0 trong 3 giây. Mỗi lần hoàn thành ghi một file logs/walk-*.json theo UTC với phiên bản, commit và kết quả. Mốc Linux tham khảo là 1,9746 m khi đi và 0,2177 m sau lệnh dừng. Chênh lệch sau lệnh dừng là độ dời theo trục X trong 3 giây. Ngưỡng smoke do lab chọn để phát hiện hồi quy, không phải tiêu chí nghiệm thu hay bảo đảm an toàn.

### Theo dõi cảm biến

- `.\lab.cmd sensors` mở bài đi bộ kèm bảng dữ liệu. Sau 9 giây mô phỏng, dùng W/S và A/D để di chuyển và xoay. Gyro (rad/s) và vận tốc (m/s) dùng trục của IMU. Gia tốc (m/s²) ước tính từ thay đổi vận tốc trong hệ tọa độ thế giới giữa hai khung hình. Khi đứng yên, giá trị này gần 0. Đây không phải tín hiệu trực tiếp từ accelerometer.
- Để xem gripper, chạy `.\.venv\Scripts\python.exe -m tools.setup_gripper` một lần rồi chạy `.\lab.cmd sensors --gripper`. Giữ C để kẹp, W để nâng, S để hạ và O để mở. F3/F4 là tổng lực pháp tuyến mô phỏng giữa chai và từng ngón phải (N). Bài này cố định thân robot và không có IMU.
- Page Up / Page Down đổi nhóm khớp. Bảng hiển thị góc (độ), vận tốc góc (rad/s), mô-men do actuator tác dụng (N·m) và số cặp vật thể đang chịu lực tiếp xúc. R đặt lại, Esc thoát. Cả hai chế độ dùng dữ liệu mô phỏng, chưa hiệu chuẩn với robot thật.

Hai demo camera đặt tư thế trực tiếp, không chạy physics cho chai và bàn. Camera chưa hiệu chuẩn. Demo đi bộ dùng mô hình vật lý độc lập trên sàn phẳng. Các demo walk và manipulation vẫn chạy độc lập bên cạnh chế độ integrated. Chưa tích hợp nhận diện, điều hướng hoặc SDK robot thật.

## Xử lý lỗi

- Thiếu Python 3.12. Kiểm tra bằng `py -0p` và dùng bản 64 bit.
- Mất mạng khi tải. Chạy lại setup. File vendor đã xác minh sẽ được dùng lại.
- Báo Missing or modified. Đổi tên thư mục vendor bị báo lỗi để giữ bản cũ rồi chạy setup. Không chỉnh checksum để bỏ qua lỗi.
- Cửa sổ không mở. Chạy smoke để kiểm tra riêng physics. Kiểm tra OpenGL và driver card màn hình trước khi thử lại giao diện.
- Muốn đổi chỗ repo sau khi cài. Tạo lại .venv tại nơi mới vì virtual environment chứa đường dẫn tuyệt đối.

## Linux x86_64

```bash
python3.12 -m venv .venv
.venv/bin/python -m tools.setup
.venv/bin/python -m pai_lab smoke
MUJOCO_GL=egl .venv/bin/python -m tools.render_check
```

Chỉ dùng EGL cho kiểm thử ngoài màn hình. Với cửa sổ tương tác cần desktop có OpenGL.

## License / Giấy phép

The original code and documentation in this repository are available under the [MIT License](LICENSE). Third-party dependencies, robot assets and pretrained model weights are downloaded separately and remain subject to their own terms.

Giấy phép [MIT](LICENSE) áp dụng cho mã nguồn và tài liệu do dự án này tạo ra. Thư viện, tài nguyên robot và trọng số mô hình tải riêng tuân theo điều khoản của từng nhà cung cấp.

## Môi trường riêng và điều khiển thủ công

Chế độ home chạy T2 với bộ kẹp JZ và bộ điều khiển đi bộ trong cùng một mô phỏng.
Sau khi cài JZ, cài gói cảnh tin cậy vào môi trường Python của lab. Đây là phần tùy chọn. Các lệnh lab khác không cần gói này.
Gói cung cấp hàm `pai_homelab.scene_path()` trả về đường dẫn tới MJCF. Ví dụ cài từ thư mục mã nguồn riêng

```powershell
.\.venv\Scripts\python.exe -m pip install --no-build-isolation --no-deps "D:\Scenes\HomeLab"
```

Có thể bỏ qua bước cài gói nếu dùng --scene với một tệp MJCF tự chứa và cấu hình JSON cùng tên.
Trong home.json, đặt mảng spawn gồm x, y (mét) và góc hướng (độ). Góc 0 hướng về +X.
Chọn sàn phẳng ở z bằng 0, có khoảng trống trước mặt. Ví dụ cho một phòng trống ở gốc tọa độ

```json
{"spawn":[0,0,0]}
```

```powershell
.\lab.cmd home --test
.\lab.cmd home
.\lab.cmd home --cameras
.\lab.cmd home --scene D:\Scenes\room.xml --spawn 0 0 90
```

--scene ưu tiên hơn biến PAI_HOME_XML, sau đó mới dùng package đã cài. Lab không tự tìm thư mục cạnh repo.
--spawn thay thế cấu hình trong tệp JSON cùng tên. --test chạy mô phỏng đứng, tiến và dừng trong 5,6 giây.
Bài thử chỉ kiểm tra độ cao thân và quãng tiến, không chứng minh tránh được vật cản.

- 1 mở góc theo robot kèm cảm biến (--walk và --sensors). 2 mở cụm camera (--cameras). 3 mở góc tay phải (--manipulation).
- W/S tiến lùi, A/D quay, mũi tên nhìn, E/Q vươn/thu tay, C/O kẹp/mở, U/J nâng/hạ.
- F điều khiển actuator fridge. Z/X/V/B điều khiển door1 đến door4 nếu hiện diện. Đây là lệnh trực tiếp vào cảnh.
- Space tạm dừng, R đặt lại, Esc thoát. G và T chỉ dùng trong lab có bàn và chai.

Chỉ nạp MJCF cục bộ tin cậy, tự chứa, dùng radian. Bộ nạp ghép worldbody, asset, actuator, visual và statistic vào T2.
Thông số solver và timestep lấy từ robot. Cảnh phải có sàn riêng, tên không trùng robot. Nhóm 3 dành cho va chạm ẩn.
Nhóm 4 và 5 dành cho tường cao và trần, ẩn ở góc 1. Không hỗ trợ include, mesh ngoài, default hay plugin của cảnh.
World N gồm tiếp xúc với mọi vật tĩnh gắn vào world. Đế, tay và kẹp dùng vật lý, không có tự động tránh vật cản.

## Ghi, xem lại và chạy tiếp thí nghiệm

Dùng với `integrated` (bàn và chai) hoặc `home` (cảnh riêng đã cài). Không cần cài thêm thư viện. Ví dụ trong Git Bash trên Windows, chạy từng lệnh từ thư mục repo. Trong PowerShell, thay `./lab.cmd` bằng `.\lab.cmd`. Trên Linux dùng `.venv/bin/python -m pai_lab`.

### Thử nhanh với chai nước

```bash
./lab.cmd integrated --test --record bottle01
./lab.cmd integrated --replay bottle01 --frame 420 --rate 0.5
./lab.cmd integrated --resume bottle01 --frame 420 --record bottle02
```

Lệnh đầu chạy tự động và ghi từ khung 0 đến 660. Khung 420 ngay trước lúc đóng kẹp. Lệnh thứ hai xem chậm từ đó. Thoát bằng Esc trước khi chạy lệnh thứ ba. Robot sẽ tạm dừng tại khung 420. Nhấn Space để tự điều khiển và thử một cách gắp khác. Bản ghi mới bắt đầu từ khung 0 và giữ tên cùng số khung của bản gốc trong metadata. Trình tự tự động T và G không tiếp tục khi khôi phục.

### Thử trong căn hộ

```bash
./lab.cmd home --record walk01
./lab.cmd home --replay walk01 --cameras
./lab.cmd home --replay walk01 --test
```

Giữ nguyên cảnh khi xem hoặc chạy tiếp. Nếu dùng `--scene` thì truyền lại đúng tệp và thêm `--spawn` nếu không có JSON đi kèm. Dùng `--test` cùng `--replay` để kiểm tra lần lượt các khung mà không cần cửa sổ. Đây là kiểm tra khả năng đọc, không đánh giá thành công của thao tác. Nếu không chỉ định `--frame`, replay bắt đầu từ đầu và resume lấy khung cuối.

| Chế độ | Phím | Tác dụng |
|---|---|---|
| Đang chạy trực tiếp | F5 | Lưu một snapshot riêng, kể cả khi không bật ghi. Tên hiện trên màn hình và terminal. |
| Đang chạy trực tiếp | F9 | Khôi phục snapshot vừa lưu trong phiên hoặc khung đã chọn bằng --resume, rồi tạm dừng. |
| Xem lại | Space | Dừng, phát tiếp hoặc phát lại khi đã đến cuối. |
| Xem lại | ← / → | Lùi hoặc tiến một khung rồi dừng. |
| Xem lại | Home / End | Đến đầu hoặc cuối. |
| Xem lại | ↑ / ↓ | Tăng hoặc giảm tốc độ mục tiêu từ 0,25× đến 2×. |
| Cả hai | 1 / 2 / 3 | Toàn cảnh, cụm camera hoặc cận tay. |

Dùng `--resume snap-...` với tên đã lưu để khôi phục sau khi đóng cửa sổ. Khi tiếp tục, các lệnh di chuyển phụ thuộc phím đang giữ. Lệnh kẹp, tay, đầu và điều khiển cửa trong cảnh được khôi phục. F9 hoặc reset trong lúc ghi có thể làm thời gian mô phỏng quay lại. Dùng số khung để xác định thứ tự. Để so sánh hai lần thử, nên dùng hai tên khác nhau.

### Dữ liệu và giới hạn

- Mỗi lần ghi tạo `logs/runs/TEN.sqlite3`. Chỉ dùng chữ Latin không dấu, số, gạch ngang và gạch dưới, bắt đầu bằng chữ hoặc số. Không ghi đè tên cũ. Git bỏ qua logs. Chỉ mở bản ghi đáng tin cậy. Bản ghi có thể chứa thông tin riêng về cảnh và chuyển động.
- Bảng `run` có thông tin mô hình, phiên bản, mốc khởi đầu, nguồn và kết quả. `passed` là bài kiểm thử tự động đạt. `completed` chỉ báo phiên thủ công kết thúc bình thường. Dữ liệu được chốt sau khung đầu, mỗi 50 khung và khi đóng. Nếu tiến trình bị tắt đột ngột, có thể mất phần cuối.
- Bảng `frames` lưu số khung, giây mô phỏng, lệnh tiến (m/s), quay (rad/s), độ cao thân (m) và lực pháp tuyến theo cặp thân (N). Mỗi khung lấy một mẫu sau chu kỳ điều khiển 20 ms. Tiếp xúc ngắn giữa hai mẫu có thể bị bỏ qua.
- Cột `snapshot` là NPZ nén chứa trạng thái tích phân MuJoCo, cảm biến, mô-men, lệnh và bộ nhớ chính sách đi bộ. Replay đọc từng khung trực tiếp, dựng lại hình camera từ cảnh 3D và không chạy suy luận. Không lưu video hay ảnh RGB gốc.
- Giữ cùng mã mô phỏng, tệp khóa vendor, XML cảnh, MuJoCo và Torch. Chương trình từ chối dữ liệu không tương thích. Sai số có thể tích lũy giữa các máy khi tiếp tục mô phỏng. Giữ lại commit và phiên bản môi trường để tái lập.
