- thư mục src chứ package ros2 gồm 2 node được viết bằng python

- thư mục firmware:
  + main.cpp là file tác giả dùng nạp vào esp32 chính (nằm trên xe, giao tiếp qua IP tĩnh + esp-now)
  + control_chip.cpp là file tác giả dùng nạp vào esp32 phụ (nằm trên điều khiển, giao tiếp với main_chip qua esp-now)
  
