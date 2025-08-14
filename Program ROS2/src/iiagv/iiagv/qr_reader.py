import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import cv2
from pyzbar.pyzbar import decode
import threading
import queue
import time

class QRCodeReaderNode(Node):
    def __init__(self):
        super().__init__('qr_code_reader_node')
        
        # Konfigurasi publisher
        self.publisher_ = self.create_publisher(String, 'qr_code_topic', 10)
        
        # Coba membuka video capture dengan mencoba perangkat kamera yang berbeda
        self.capture = self.try_open_camera([0, 1, 2, 3, 4])  # Daftar perangkat yang akan dicoba

        if self.capture is None:
            self.get_logger().error('Tidak dapat mengakses perangkat kamera')
            return
        
        # Konfigurasi optimasi video capture
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)  # Resolusi lebih rendah
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.capture.set(cv2.CAP_PROP_FPS, 30)  # Set frame rate
        
        # Queue untuk manajemen frame
        self.frame_queue = queue.Queue(maxsize=2)
        
        # Flag untuk kontrol threading
        self.is_running = True
        
        # Mulai thread untuk pembacaan video
        self.capture_thread = threading.Thread(target=self.capture_frames)
        self.capture_thread.start()
        
        # Timer untuk pemrosesan QR Code
        self.timer = self.create_timer(0.1, self.process_qr_code)

    def try_open_camera(self, device_indices):
        """Coba membuka kamera dari daftar perangkat yang diberikan"""
        for index in device_indices:
            capture = cv2.VideoCapture(index)
            if capture.isOpened():
                self.get_logger().info(f'Kamera ditemukan di /dev/video{index}')
                return capture
            capture.release()
        
        # Jika tidak ada perangkat yang bisa dibuka
        return None

    def capture_frames(self):
        """Thread untuk mengambil frame secara kontinyu"""
        while self.is_running:
            ret, frame = self.capture.read()
            if not ret:
                break
            
            # Kosongkan queue jika penuh
            if not self.frame_queue.empty():
                try:
                    self.frame_queue.get_nowait()
                except queue.Empty:
                    pass
            
            # Masukkan frame baru
            try:
                self.frame_queue.put(frame, block=False)
            except queue.Full:
                pass
            
            time.sleep(0.03)  # Kontrol rate frame

    def process_qr_code(self):
        """Proses QR Code dari queue frame"""
        try:
            # Ambil frame terbaru
            frame = self.frame_queue.get(block=False)
            
            # Resize untuk percepatan pemrosesan
            frame_small = cv2.resize(frame, (320, 240))
            
            # Dekode QR Code
            decoded_objects = decode(frame_small)
            
            for obj in decoded_objects:
                qr_data = obj.data.decode('utf-8')
                msg = String()
                msg.data = qr_data
                self.publisher_.publish(msg)
                self.get_logger().info(f'QR Code terdeteksi: {qr_data}')
                
                # Gambar kotak di sekitar QR Code
                points = obj.polygon
                if len(points) > 4:
                    hull = cv2.convexHull(
                        np.array([point for point in points], dtype=np.float32)
                    )
                    cv2.polylines(frame, [hull], True, (0, 255, 0), 3)
            
            # Tampilkan frame
            cv2.imshow('QR Code Reader', frame)
            cv2.waitKey(1)
        
        except queue.Empty:
            pass
        except Exception as e:
            self.get_logger().error(f'Error processing frame: {str(e)}')

    def destroy(self):
        """Metode pembersihan"""
        self.is_running = False
        self.capture_thread.join()
        self.capture.release()
        cv2.destroyAllWindows()

def main(args=None):
    rclpy.init(args=args)
    
    try:
        qr_reader = QRCodeReaderNode()
        if qr_reader.capture is None:
            rclpy.shutdown()  # Jika tidak ada kamera yang dapat diakses
            return
        
        rclpy.spin(qr_reader)
    except KeyboardInterrupt:
        pass
    finally:
        qr_reader.destroy()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
