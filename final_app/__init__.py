"""Robot cờ vua five-bar, bản tổng hợp cuối cùng.

* Chơi cờ như ``desktop_app`` (chessrobot): camera + YOLO nhận nước đi của người, Stockfish, FSM, VERIFY bằng camera, khay quân bị ăn.
* Cánh tay thật chạy qua firmware trong ``firmware/`` (firmware test ``thuphancung``: ST 1/2 khớp, ST 3 trục Z A4988, SV / LIMSAFE / SCAN / CAP, dòng STAT).
* Điều khiển thủ công như ``fivebar_app`` (thêm trục Z và tay kẹp thật), kiểm tra toàn bộ phần cứng như ``hw_tester_gui.py``,
  cấu hình phần cứng như ``fivebar_app`` (thêm thông số Z, servo, tốc độ), kiểm tra camera và YOLO.
"""
