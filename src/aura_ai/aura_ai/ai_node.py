# --- Standard Python Imports ---
import cv2
import subprocess
import numpy as np
from ultralytics import YOLO
import time
import threading
from collections import deque
import os

# --- ROS2 Imports ---
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image  # For debug image
from cv_bridge import CvBridge     # For debug image

# --- Your Custom Message Import ---
from aura_interfaces.msg import Detection # <-- IMPORTANT


# ==============================================================================
# ⬇️ 1. PASTE YOUR ENTIRE WORKING YOLODetector CLASS HERE ⬇️
#    (The one we just finished, with MJPEG support)
# ==============================================================================

class YOLODetector:
    def __init__(self, model_path, frame_size=(384, 384)):
        self.frame_size = frame_size
        self.model = YOLO(model_path)
        self.current_frame = None
        self.frame_lock = threading.Lock()
        self.stream_process = None
        self.is_running = False
        self.thread = None
        self.stderr_thread = None
        
        # FPS tracking
        self.frame_times = deque(maxlen=30)
        self.detection_times = deque(maxlen=30)
        self.frame_count = 0
        
    def start_stream(self):
        """Start continuous video stream (MJPEG Mode)"""
        print("🚀 [AINode] Starting video stream (MJPEG Mode)...")
        os.system('pkill -f rpicam-vid 2>/dev/null')
        time.sleep(1)
        self.is_running = True
        
        command = [
            'rpicam-vid', '-t', '0',
            '--width', str(self.frame_size[0]),
            '--height', str(self.frame_size[1]),
            '--codec', 'mjpeg',
            '--output', '-',
            '--nopreview', '--framerate', '30'
        ]
        
        print(f"🔩 [AINode] Running command: {' '.join(command)}")
        
        self.stream_process = subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            bufsize=0
        )
        
        self.thread = threading.Thread(target=self._read_frames)
        self.thread.daemon = True
        self.thread.start()
        
        self.stderr_thread = threading.Thread(target=self._read_stderr)
        self.stderr_thread.daemon = True
        self.stderr_thread.start()
        print("✅ [AINode] Video stream started")
        return True

    def _read_stderr(self):
        """Continuously read stderr from the stream process for debugging"""
        print("🐛 [AINode] STDERR monitoring thread started")
        while self.is_running and self.stream_process and self.stream_process.stderr:
            try:
                line = self.stream_process.stderr.readline()
                if line:
                    print(f"[RPICAM_STDERR] {line.decode('utf-8').strip()}")
                else:
                    break
            except Exception as e:
                print(f"❌ [AINode] STDERR read error: {e}")
                break
        print("🐛 [AINode] STDERR monitoring thread stopped")

    def _read_frames(self):
        """Continuously read MJPEG frames from video stream"""
        print("📹 [AINode] Frame reading thread started (MJPEG Mode)")
        stream_bytes = bytearray()
        
        while self.is_running and self.stream_process:
            try:
                chunk = self.stream_process.stdout.read(4096)
                if len(chunk) == 0:
                    print("📹 [AINode] Frame reading: 0 bytes received, stream ended.")
                    break
                
                stream_bytes.extend(chunk)
                start = stream_bytes.find(b'\xff\xd8')
                end = stream_bytes.find(b'\xff\xd9')
                
                while start != -1 and end != -1 and end > start:
                    jpg_data = stream_bytes[start:end+2]
                    stream_bytes = stream_bytes[end+2:]
                    
                    frame = cv2.imdecode(np.frombuffer(jpg_data, dtype=np.uint8), cv2.IMREAD_COLOR)
                    
                    if frame is not None:
                        with self.frame_lock:
                            self.current_frame = frame
                        self.frame_count += 1
                        self.frame_times.append(time.time())
                    
                    start = stream_bytes.find(b'\xff\xd8')
                    end = stream_bytes.find(b'\xff\xd9')
                        
                if len(stream_bytes) > (1024 * 1024 * 5): # 5 MB limit
                     print("⚠️ [AINode] MJPEG buffer > 5MB, clearing to resync...")
                     stream_bytes = bytearray()
            except Exception as e:
                print(f"❌ [AINode] Frame reading error (MJPEG): {e}")
                stream_bytes = bytearray()
                time.sleep(0.1)
        print("📹 [AINode] Frame reading thread stopped")
    
    def get_current_frame(self):
        """Get the current frame with thread safety"""
        with self.frame_lock:
            if self.current_frame is not None:
                return self.current_frame.copy()
        return None
    
    def get_detections(self, frame):
        """Get detections from frame"""
        if frame is None:
            return [], None
        
        detection_start = time.time()
        results = self.model(frame, verbose=False)
        self.detection_times.append(detection_start)
        
        detections = []
        for r in results:
            if r.boxes is not None:
                for box in r.boxes:
                    det = {
                        "class_id": int(box.cls[0]),
                        "class_name": self.model.names[int(box.cls[0])],
                        "confidence": float(box.conf[0]),
                        "bbox": list(map(int, box.xyxy[0])) # [x1, y1, x2, y2]
                    }
                    detections.append(det)
        
        # Return detections and the annotated frame
        annotated_frame = results[0].plot() # Get annotated frame from YOLO
        return detections, annotated_frame

    def stop(self):
        """Stop the video stream"""
        if not self.is_running:
            return
        print("🛑 [AINode] Stopping video stream...")
        self.is_running = False
        
        if self.stream_process:
            self.stream_process.terminate()
            try:
                self.stream_process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.stream_process.kill()
            self.stream_process = None
        
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1)
        if self.stderr_thread and self.stderr_thread.is_alive():
            self.stderr_thread.join(timeout=1)
            
        os.system('pkill -f rpicam-vid 2>/dev/null')
        print("✅ [AINode] Video stream stopped.")

    def calculate_fps(self, times_queue):
        """Calculate FPS from timestamps queue"""
        if len(times_queue) < 2: return 0.0
        time_diffs = [times_queue[i] - times_queue[i-1] for i in range(1, len(times_queue))]
        time_diffs = [diff for diff in time_diffs if diff > 0]
        if not time_diffs: return 0.0
        avg_time = sum(time_diffs) / len(time_diffs)
        return 1.0 / avg_time if avg_time > 0 else 0.0


# ==============================================================================
# ⬇️ 2. YOUR NEW ROS2 NODE CLASS ⬇️
# ==============================================================================

class AINode(Node):
    def __init__(self):
        super().__init__('aura_ai_node')
        self.get_logger().info('🚀 Aura AI Node (Fast) starting up...')

        # --- Parameters ---
        # You can add declarations here to make them configurable
        self.model_path = '/home/akari/best_ncnn_model' # Or get from parameter
        self.frame_size = (384, 384)
        self.detection_interval = 0.03 # ~33 FPS
        
        # --- Publishers ---
        self.detection_pub = self.create_publisher(
            Detection, 
            'aura/detections', 
            10)
        
        # This publisher is for debugging. It only publishes if someone is listening!
        self.debug_image_pub = self.create_publisher(
            Image,
            'aura/debug_image',
            1)
        self.bridge = CvBridge()

        # --- Create and Start the Detector ---
        self.detector = YOLODetector(self.model_path, self.frame_size)
        self.detector.start_stream()

        # --- Warm-up Period ---
        self.get_logger().info('⏳ Waiting for camera stream to stabilize (3s)...')
        warmup_start = time.time()
        while time.time() - warmup_start < 3.0:
            if self.detector.get_current_frame() is not None:
                self.get_logger().info('✅ First frame received!')
                break
            time.sleep(0.1)
        
        if self.detector.get_current_frame() is None:
            self.get_logger().error('❌ No frames received from camera! Shutting down.')
            self.detector.stop()
            self.destroy_node() # Quit the node
            return

        self.get_logger().info('🎯 Stream stable. Starting detection loop.')

        # --- Start the main detection loop in a separate thread ---
        self.running = True
        self.thread = threading.Thread(target=self.run_detection_loop, daemon=True)
        self.thread.start()

    def stop_detector(self):
        self.running = False
        if self.thread.is_alive():
            self.thread.join(timeout=1)
        self.detector.stop()

    """def run_detection_loop(self):
        #This is the main loop that runs in a separate thread
        last_status_log = time.time()
        
        while self.running and rclpy.ok():
            try:
                frame = self.detector.get_current_frame()
                if frame is None:
                    time.sleep(0.01) # Wait for a frame
                    continue
                
                # --- Run Detection ---
                detections, annotated_frame = self.detector.get_detections(frame)

                # --- Publish Detections ---
                if detections:
                    # self.get_logger().info(f"Found {len(detections)} objects") # Uncomment for debug
                    for det in detections:
                        # ‼️ ADAPT THIS: Match these keys to your Detection.msg fields
                        msg = Detection()
                        msg.class_name = det['class_name']
                        msg.confidence = det['confidence']
                        
                        # Assuming your .msg uses a float array for bbox
                        # You MUST change this to match your Detection.msg
                        bbox = det['bbox']
                        msg.bbox = [float(bbox[0]), float(bbox[1]), float(bbox[2]), float(bbox[3])]
                        
                        self.detection_pub.publish(msg)

                # --- "Lazy" Debug Image Publishing ---
                # This code only runs if RViz or another node is subscribed,
                # so it's very efficient.
                if self.debug_image_pub.get_subscription_count() > 0:
                    try:
                        img_msg = self.bridge.cv2_to_imgmsg(annotated_frame, 'bgr8')
                        img_msg.header.stamp = self.get_clock().now().to_msg()
                        self.debug_image_pub.publish(img_msg)
                    except Exception as e:
                        self.get_logger().warn(f"Failed to publish debug image: {e}")

                # --- FPS Status Log ---
                current_time = time.time()
                if current_time - last_status_log >= 5.0:
                    cap_fps = self.detector.calculate_fps(self.detector.frame_times)
                    det_fps = self.detector.calculate_fps(self.detector.detection_times)
                    self.get_logger().info(f"📊 STATUS: Capture {cap_fps:.1f} FPS | Detection {det_fps:.1f} FPS")
                    last_status_log = current_time

                time.sleep(self.detection_interval) # Control loop speed
                
            except Exception as e:
                self.get_logger().error(f'Detection loop error: {e}')
                time.sleep(1)
"""
# In aura_ws/src/aura_ai/aura_ai/ai_node.py

    def run_detection_loop(self):
        """This is the main loop that runs in a separate thread"""
        last_status_log = time.time()
        
        while self.running and rclpy.ok():
            try:
                frame = self.detector.get_current_frame()
                if frame is None:
                    time.sleep(0.01) # Wait for a frame
                    continue
                
                # --- Run Detection ---
                detections, annotated_frame = self.detector.get_detections(frame)

                # --- Publish Detections ---
                if detections:
                    for det in detections:
                        # 1. Unpack YOLO's [x1, y1, x2, y2] pixel coordinates
                        x1, y1, x2, y2 = det['bbox']
                        
                        # 2. Calculate Center, Width, Height
                        center_x = (x1 + x2) / 2.0
                        center_y = (y1 + y2) / 2.0
                        width = x2 - x1
                        height = y2 - y1
                        
                        # 3. Create and populate the custom message
                        msg = Detection()
                        
                        # Map fields
                        msg.label = det['class_name']      # string label
                        msg.confidence = det['confidence'] # float32 confidence
                        msg.x = float(center_x)            # float32 x (center)
                        msg.y = float(center_y)            # float32 y (center)
                        msg.width = float(width)           # float32 width
                        msg.height = float(height)         # float32 height
                        
                        # Georeferencing is done externally; setting to 0.0
                        msg.latitude = 0.0                 # float64 latitude
                        msg.longitude = 0.0                # float64 longitude
                        
                        self.detection_pub.publish(msg)

                # --- "Lazy" Debug Image Publishing ---
                if self.debug_image_pub.get_subscription_count() > 0 and annotated_frame is not None:
                    try:
                        img_msg = self.bridge.cv2_to_imgmsg(annotated_frame, 'bgr8')
                        img_msg.header.stamp = self.get_clock().now().to_msg()
                        self.debug_image_pub.publish(img_msg)
                    except Exception as e:
                        self.get_logger().warn(f"Failed to publish debug image: {e}")

                # --- FPS Status Log ---
                current_time = time.time()
                if current_time - last_status_log >= 5.0:
                    cap_fps = self.detector.calculate_fps(self.detector.frame_times)
                    det_fps = self.detector.calculate_fps(self.detector.detection_times)
                    self.get_logger().info(f"📊 STATUS: Capture {cap_fps:.1f} FPS | Detection {det_fps:.1f} FPS")
                    last_status_log = current_time

                time.sleep(self.detection_interval) # Control loop speed
                
            except Exception as e: # <--- Exception block handling all errors in the loop
                self.get_logger().error(f'Detection loop error caught: {e}')
                time.sleep(1) # Sleep to prevent rapid error looping
def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = AINode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n🛑 Shutting down...")
    except Exception as e:
        if node:
            node.get_logger().fatal(f'Unhandled exception: {e}')
        else:
            print(f'Unhandled exception: {e}')
    finally:
        if node:
            node.get_logger().info('Cleaning up and stopping detector...')
            node.stop_detector()
            node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
