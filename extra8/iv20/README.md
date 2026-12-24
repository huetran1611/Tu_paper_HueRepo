# Table IV – Full AMSTS trong 20 phút

Bốn workflow `.github/workflows/table-iv20-{1,2,3,4}.yml` chạy độc lập. Mỗi workflow có 48 cặp instance và cấu hình, mỗi cặp 5 seed, tối đa 10 job đồng thời. Cả bốn dùng tối đa 40 job. Mỗi job chạy một tiến trình tìm kiếm.

## Chuẩn bị

Chạy `/Users/huetran/anaconda3/bin/python -B extra8/iv20/prepare.py` ở thư mục gốc khi đổi dữ liệu. Script đọc sheet Lượt của `result_0.95/Archive_095/Table IV_chưa chốt.xlsx`, đối chiếu từng tệp với data_0.95, xuất starts.json và bốn workflow. Các seed được tạo ngẫu nhiên lần đầu và giữ lại khi tạo lại kế hoạch. Mỗi cặp dùng cùng một nghiệm lưu trữ cho năm seed.

## GitHub Actions

Nhánh chạy cần có bốn workflow, extra8/iv, extra8/iv20, extra8/parameters.json và 32 tệp ZIP trong extra8/inputs tương ứng với các instance của kế hoạch. Không cần đưa Excel lên GitHub. Thêm hoặc thay đổi `extra8/iv20/launch.txt` trong lần push muốn chạy cả bốn phần. Có thể kích hoạt riêng từng phần bằng workflow_dispatch khi workflow đã có trên nhánh mặc định. Tránh kích hoạt hai lần cho cùng đợt.

## Kết quả

Bản biên dịch -DIV20 dùng bộ khởi tạo v3 của AMSTS và kiểm tra lại nghiệm đã lưu. Chọn nghiệm mới khi khả thi và có makespan nhỏ hơn. Khi bằng nhau hoặc init bất khả thi, chọn nghiệm lưu. Đồng hồ 1.200 giây chỉ tính pha tìm kiếm. Mỗi job có tối đa 35 phút cho toàn bộ các bước. Không có giới hạn số vòng lặp theo kích thước instance.

Mỗi artifact chứa task.json, solver.log và JSON kết quả. Trong kết quả, choice ghi hai objective và nguồn được chọn. init_s trống khi init không khả thi. elapsed_seconds đo thời gian tìm kiếm, measured_elapsed_s và cpu_seconds tính cho cả tiến trình solver. Giữ nguồn nghiệm và cờ improved khi tổng hợp. Năm lượt có thể dùng chung nghiệm xuất phát và có thể trả về cùng một tuyến. Khi chạy lại job, đối chiếu instance, mode, kg và seed để tránh tính lặp.
