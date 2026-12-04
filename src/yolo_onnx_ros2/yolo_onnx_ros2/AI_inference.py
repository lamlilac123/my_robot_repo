'''
giới thiệu: đoạn code này chính là sự gộp lại giữa node đọc cam (c++) và node infer AI (python) 

mục đích: 
- hạn chế được những lỗi ở c++ (ngôn ngữ mà tác giả chỉ hiểu đến mức ứng dụng trung bình)
- tránh được độ trễ khi publish cả tấm ảnh từ node đọc cam -> node infer
- ôn lại về ros2 một tí vì lâu chưa code node lại

hỗ trợ: 
- Claude sẽ được dùng để hỏi về cú pháp (API xử lý) phức tạp và nhiều tham số, kèm theo ý tưởng đa luồng 2 thread
- Bên cạnh đó, tác giả cũng sẽ dùng lại các khung sườn và ý tưởng từ node cũ cho tiết kiệm tgian và ôn tập hiệu quả

cải tiến: tối ưu lại code cho đặc thù bài toán nhận diện 1 class duy nhất
''' 

import rclpy
import cv2
import threading
import time
import atexit

import onnxruntime as ort
import numpy as np

from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from threading import Thread

import os
from ament_index_python.packages import get_package_share_directory

# Lấy đường dẫn tự động tới file pou.onnx
model_normal_name = "final_wheel_detect.onnx"
pkg_share = get_package_share_directory('yolo_onnx_ros2')

MODEL_ONNX_PATH = os.path.join(pkg_share, 'models', model_normal_name)
IP_CAM_URL = "http://192.168.0.175:8081/video" 


class inference_node(Node):
    def __init__(self):
        super().__init__("Inference_Node")
        
        self.cap = cv2.VideoCapture(IP_CAM_URL)
        if not self.cap.isOpened():
            self.get_logger().info("\n\n\n\n KHÔNG MỞ ĐƯỢC CAMERA! \n\n\n\n")
            exit()
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.get_logger().info(f"fps thực: {self.cap.get(cv2.CAP_PROP_FPS)}")
        
        self.RECORD = True   # True = ghi clip, False = tắt

        self.model = ort.InferenceSession(MODEL_ONNX_PATH)
        self.input_name = self.model.get_inputs()[0].name
        
        self.init_tracker()
        self.Kp = 0.08
        self.in_w = 352
        self.in_h = 288
        self.max_angle_one_side_horizon = 55
        self.max_angle_one_side_vertical = 35
        self.base_confidence = 0.55


        self.last_pan_angle = 90
        self.last_tilt_angle = 90


        self.servo_pub_ = self.create_publisher(Int32MultiArray, "servo_angles", 1)
 
        self.latest_frame = None
        self.new_frame = threading.Event()   # dùng bật cờ cho infer

        self.camera_thread = threading.Thread(target=self.read_camera, daemon=True)
        self.camera_thread.start()

        self.inference_thread = threading.Thread(target=self.run_inference, daemon=True)
        self.inference_thread.start()

    def init_tracker(self):
        # --- tracking ---
        self.tracking = False
        self.lost = 0
        self.max_lost = 30            # mất quá 25 khung (khoảng ~1 giây) -> bỏ track
        self.gate_px = 0.25 * 640    # dc cập nhật khi chạy, đây là giá trị đệm
        self.init_confidence = 0.6  # muốn BẮT ĐẦU track thì phải chắc hơn base_confidence

        kf = cv2.KalmanFilter(4, 2)  # trạng thái [x, y, vx, vy], đo được [x, y]
        kf.transitionMatrix = np.array([[1,0,1,0],
                                        [0,1,0,1],
                                        [0,0,1,0],
                                        [0,0,0,1]], np.float32)
        kf.measurementMatrix = np.array([[1,0,0,0],
                                        [0,1,0,0]], np.float32)
        kf.processNoiseCov     = np.eye(4, dtype=np.float32) * 1e-2  # tăng -> bám nhanh hơn, giảm -> mượt hơn
        kf.measurementNoiseCov = np.eye(2, dtype=np.float32) * 1e-1  # tăng -> tin detector ít hơn
        kf.errorCovPost        = np.eye(4, dtype=np.float32)
        self.kf = kf
        self.last_pos = None      # vị trí lọc cuối cùng, dùng làm mốc khi đã mất track

    def record_frame(self, frame):
        if not self.RECORD:
            return
        if not hasattr(self, "_writer"):
            h, w = frame.shape[:2]
            name = time.strftime("clip_%Y%m%d_%H%M%S.mp4")
            self._writer = cv2.VideoWriter(name, cv2.VideoWriter_fourcc(*'mp4v'), 30, (w, h))
        self._writer.write(frame)

    def notify_servo_angle(self, xcent, ycent, width, height):
        half_width = width // 2
        half_height = height // 2
        
        #tính erorr: 0 độ nằm gần gốc -> âm thì là giảm góc -> dương là tăng góc
        x_error = xcent - half_width
        y_error = ycent - half_height

        if(abs(x_error) < 20):
            x_error = 0
        if(abs(y_error) < 14):
            y_error = 0


        # self.max_angle_one_side là lệch tối đa về 1 phía mà cam có thể thấy dc mà ko cần xoay 
        # dữ liệu đo ước lương và đo đạc từ webcam laptop
        x_angle_error = -1*int(self.Kp*(x_error / half_width)*self.max_angle_one_side_horizon)
        y_angle_error = -1*int(self.Kp*(y_error / half_height)*self.max_angle_one_side_vertical)

        x_angle_error = max(-4, min(4, x_angle_error))
        y_angle_error = max(-4, min(4, y_angle_error))


        x_aim_angle = max(0, min(180, self.last_pan_angle + x_angle_error))
        y_aim_angle = max(0, min(180, self.last_tilt_angle + y_angle_error))

        if(abs(self.last_pan_angle - x_aim_angle) != 0 or abs(self.last_tilt_angle - y_aim_angle) != 0):
            #publish lên cho writer
            msg = Int32MultiArray()
            msg.data = [x_aim_angle, y_aim_angle]
            self.servo_pub_.publish(msg)

            self.last_pan_angle = x_aim_angle
            self.last_tilt_angle = y_aim_angle
            #self.get_logger().info(f"X Aim angle: {x_aim_angle} | Y Aim Angle: {y_aim_angle}")
        else:
            pass
            #self.get_logger().info(f"trùng lặp data")

    def read_camera(self):
        while rclpy.ok():
            ok, frame = self.cap.read()
            if not ok:
                continue
            self.latest_frame = frame   
            self.new_frame.set()

    def postprocess_coordinate(self, output_cx_cy_wh, W, H):
        cx, cy, w, h = output_cx_cy_wh[:4]
        # đổi tọa độ từ hệ ảnh input của model sang ảnh gốc
        # in_w, in_h là kích thước input của model
        scale_x = W / self.in_w
        scale_y = H / self.in_h
        cx *= scale_x
        w  *= scale_x
        cy *= scale_y
        h  *= scale_y

        # đổi từ (tâm, rộng, cao) sang (min, max)
        xmin = int(cx - w / 2)
        ymin = int(cy - h / 2)
        xmax = int(cx + w / 2)
        ymax = int(cy + h / 2)

        # chặn không cho vượt ra ngoài ảnh
        xmin = max(0, xmin)
        ymin = max(0, ymin)
        xmax = min(W - 1, xmax)
        ymax = min(H - 1, ymax)

        return ((cx, cy), (xmin, ymin, xmax, ymax))

    def update_track(self, outputs, W, H):
        cand = outputs[outputs[:, 4] > self.base_confidence]

        # mốc để so khoảng cách: vị trí dự đoán (đang track) hoặc vị trí cũ (đã mất)
        if self.tracking:
            pred = self.kf.predict()
            anchor = (float(pred[0, 0]), float(pred[1, 0]))
        else:
            anchor = self.last_pos            # None nếu chưa từng thấy vật

        row = None
        if len(cand) > 0:
            cxs = cand[:, 0] * W / self.in_w
            cys = cand[:, 1] * H / self.in_h

            if anchor is None:
                # lần đầu tiên: chưa có mốc nên buộc phải chọn theo conf
                best = cand[np.argmax(cand[:, 4])]
                if best[4] > self.init_confidence:
                    row = best
            else:
                dist = np.hypot(cxs - anchor[0], cys - anchor[1])
                if self.tracking:
                    gate = self.gate_px * min(1 + 0.1 * self.lost, 1.3)
                else:
                    gate = self.gate_px * 2   # đã mất track: cổng rộng hơn chút để bắt lại
                idx = np.where(dist < gate)[0]
                if len(idx) > 0:
                    row = cand[idx[np.argmin(dist[idx])]]   # gần mốc nhất

        if row is None:
            if self.tracking:
                self.lost += 1
                self.kf.statePost[2:] = 0     # xoá vận tốc để mốc không trôi
                if self.lost > self.max_lost:
                    self.tracking = False
            return None

        (cx, cy), bbox = self.postprocess_coordinate(row[:4], W, H)

        if not self.tracking:
            self.kf.statePost = np.array([[cx], [cy], [0], [0]], np.float32)
            self.tracking = True
        else:
            self.kf.correct(np.array([[cx], [cy]], np.float32))
        self.lost = 0

        sx, sy = float(self.kf.statePost[0, 0]), float(self.kf.statePost[1, 0])
        self.last_pos = (sx, sy)
        return (sx, sy), bbox, float(row[4])

    def run_inference(self):
        while rclpy.ok():
            if not self.new_frame.wait(timeout=1.0):
                continue

            self.new_frame.clear()
            cv_img = self.latest_frame        
            H, W, _ = cv_img.shape
            self.gate_px = 0.4 * W    # vật được phép nhảy tối đa ~40% bề ngang ảnh mỗi khung
            #self.get_logger().info(f"H: {H} | W: {W}")


            # infer bằng ort
            t0 = time.perf_counter()
            input_tensor = cv2.dnn.blobFromImage(cv_img, 1/255, (self.in_w, self.in_h), swapRB=True)
            t1 = time.perf_counter()
            outputs = self.model.run(None, {self.input_name:input_tensor})
            outputs = np.squeeze(outputs).T         
            t2 = time.perf_counter()
            '''
            ouputs:
            - shape = (số_vật_thể, 4(tọa_độ)+số_class) -> sau 4 tọa độ là confidence cho từng class (tổng khác 1)
            - tọa độ: tâm x, tâm y, chiều rộng, chiều cao
            '''
            # track object
            result = self.update_track(outputs, W, H)
            t2b = time.perf_counter()

            if result is not None:
                (cx, cy), (xmin, ymin, xmax, ymax), conf = result
                self.notify_servo_angle(int(cx), int(cy), W, H)

                cv2.line(cv_img, (W//2, H//2), (int(cx), int(cy)), (0, 255, 0), 3)
                cv2.rectangle(cv_img, (xmin, ymin), (xmax, ymax), (255, 0, 0), 4)
                cv2.putText(cv_img, f"{conf:.2f}", (xmin, ymin), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (100, 100, 255), 2, cv2.LINE_AA)
            else:
                pass
                #self.get_logger().info(f"mất vật (lost={self.lost}) -> giữ nguyên góc")
                
            self.record_frame(cv_img)
            t3 = time.perf_counter()
            cv2.imshow('visualization', cv_img)
            cv2.waitKey(1)
            t4 = time.perf_counter()


            # đo được: preprocess~1ms | inference~14ms | postprocess~3ms | visualization~6ms  
            # tổng cả thread infer khoảng 22ms-30ms

           # self.get_logger().info(f"pre {1000*(t1-t0):.0f} | infer {1000*(t2-t1):.0f} | track {1000*(t2b-t2):.0f} | post {1000*(t3-t2):.0f} | show {1000*(t4-t3):.0f} ms")




def main(args=None):
    rclpy.init(args=args)
    try:
        node = inference_node()
        rclpy.spin(node)
    finally:
        if hasattr(node, "_writer"):
            node._writer.release()
        node.cap.release() 
        node.destroy_node() 
        cv2.destroyAllWindows()
        rclpy.shutdown()

if __name__ == "__main__":
    main()

# cần sửa-thêm: max_angle_one_side khi đổi cam, cần coi kĩ lại chỗ tính góc xoay khi dùng cam rời, hỏi thêm về preprocess