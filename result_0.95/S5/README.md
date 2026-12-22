# S5 — MILP V1 cold start

Gói chạy gồm .github/workflows/s5-v1-cold-10h.yml và result_0.95/S5/V1. Workflow chạy thủ công bằng workflow_dispatch sau khi có mặt ở nhánh mặc định. Không cần dữ liệu AMSTS hay bảng nghiệm cũ. CPLEX_96.csv là danh sách đối chiếu riêng, không được đưa vào container. Giai đoạn bổ sung sau timeout đã đặt bằng 0.

## Hạ tầng
Dùng runner Linux tự quản lý, nhãn cplex-221, Docker hỗ trợ giới hạn bộ nhớ và swap. Dùng máy cô lập trong repo riêng, chỉ cho phép workflow tin cậy. Cần có sẵn image nội bộ s5-cplex:22.1.1 chứa python3, CPLEX 22.1.1 đầy đủ được phép sử dụng, docplex và psutil tương thích. Không đưa bộ cài thương mại hay khóa cấp phép vào Git. Image phải chạy được offline với UID của tài khoản runner. Workflow không tự tải image hoặc cài phần mềm.

Mỗi job chỉ chạy một lượt. Giới hạn 10.000.000.000 byte cho toàn container, không dùng swap, 1 CPU. Dành thêm bộ nhớ cho máy chủ, Docker và runner, dùng ổ đĩa đủ lớn cho node files. WorkMem 1.024 MB phục vụ quản lý bộ nhớ CPLEX và dùng node file nén. Giới hạn cứng nằm ở Docker. Node files là dữ liệu tạm của từng job.

## Chạy
Thử batch 6 trước, sau đó 10, 12 và 20 hoặc chọn all một lần. Cả bốn batch đều có 12 tên × 2 đội xe. Chọn parallel theo số máy, CPU, RAM và giấy phép. Lượt giải kết thúc khi đạt trạng thái kết thúc của CPLEX hoặc đủ 36.000 giây wall clock tính riêng thời gian solve. Job có 660 phút gồm thời gian tạo mô hình, giải và tải log. Không ghép hai job 5 tiếng.

Mã solver lấy từ huetran1611/TD-PVRPD-MT tại 7091667fea90b4719937ca6950f692a1a52e55a1, tệp milp_time_depentdent/mssvtde_solver_edge_time.py. Wrapper kiểm tra số MIP start bằng 0, VI1–VI3 và cài đặt seed 42, một thread, gap tương đối 1e-4. Không thay đổi formulation. Lưu nghiệm tạm chỉ để kiểm tra, không đọc để bắt đầu lại.

## Báo cáo
Lưu protocol.json, cplex.log, result.json, state.json và incumbent.json nếu có. Dùng solver_seconds, objective_Cmax và best_bound từ lần giải thực tế. Khi không có nghiệm sau đủ thời gian dùng None. Phân biệt OptimalTolerance với tối ưu đã chứng minh khi trình bày. OOM, lỗi runner, lỗi license hoặc mất artifact phải đánh dấu lỗi và chạy lại từ đầu, không tính là None. Nếu muốn ép tối ưu chính xác cần thay đổi tolerance trước khi chạy và nêu rõ trong paper.

## Triển khai Tu_paper_HueRepo
Push lên codex/s5-v1-cold chỉ chạy kiểm tra dữ liệu bằng GitHub-hosted runner. Cold V1 bị bỏ qua có chủ đích. Sau khi workflow có trên nhánh mặc định và đã có runner Linux cô lập với nhãn cplex-221, dùng Run workflow. Số job song song là giới hạn, không tạo thêm runner. Với repo công khai, nên dùng một repo riêng tư hoặc runner tạm thời dành riêng cho mã tin cậy. Không gửi giấy phép, CPLEX runtime hay token qua artifact.

Nguồn đối chiếu là run 46258125331 trong Tu_paper_HueRepo (AMSTS) và 49106483615 trong TD-PVRPD-MT (MILP). Mã V1 dùng commit 7091667fea90b4719937ca6950f692a1a52e55a1. Thí nghiệm S5 không dùng các nghiệm và giới hạn cũ. Tất cả các lần bắt đầu lại đều chạy từ đầu. Chỉ chạy lại các job lỗi hạ tầng, giữ kết quả hợp lệ kể cả khi hết thời gian mà không tìm thấy incumbent.

## GitHub-hosted 5h + 5h

Workflow s5-v1-hosted.yml chạy khi cập nhật V1/start-hosted.txt trên nhánh codex/s5-v1-cold. CPLEX 22.2, mỗi job dùng một luồng và giới hạn bộ nhớ 10 GB. Tối đa 20 job giải song song. Phase 1 chạy cả 96 cấu hình từ đầu với seed 42, giới hạn 18.000 giây. Sau khi tất cả kết thúc, chỉ ca hết giờ có nghiệm hợp lệ được chuyển sang Phase 2. Phase 2 dùng seed 43, nhận tuyến của chính ca đó qua MIP start, tạo cây mới và chạy tối đa 18.000 giây. Hai lượt độc lập có tổng ngân sách tối đa 10 giờ. Không sử dụng nghiệm heuristic bên ngoài.

Artifact p1-* và p2-* lưu kết quả, log và thông số. s5-summary lưu UB nhỏ nhất, LB lớn nhất, phase cho nghiệm tốt nhất và thời gian giải cộng dồn. Kiểm tra mục review trước khi lập bảng. Ca thiếu kết quả hoặc lỗi cần kiểm tra riêng.
