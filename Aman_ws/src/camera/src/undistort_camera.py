#!/usr/bin/env python2

import rospy
import numpy as np
import cv2
from sensor_msgs.msg import CompressedImage
#from sense_lib import topics

class HighFPSCameraProcessor:
    def __init__(self):
        rospy.init_node('camera_processor', anonymous=True)
        rospy.loginfo("Initializing High-Performance Camera Processor...")

        # --- LOAD CALIBRATION MATRICES ---
        # Load your specific calibration parameters once during startup
        camera_settings = np.load('/home/jetbot/Aman_ENV/EVC/Aman_ws/calibrations/mse=0.6576723536152839.npz')
        mtx = camera_settings["mtx"]
        dist = camera_settings["dist"]
        newcameramtx = camera_settings["newcameramtx"]
        self.roi = camera_settings["roi"]

        # --- IMAGE DIMENSIONS ---
        # Modify these values to match your exact camera configuration (e.g., 640x480)
        self.width = rospy.get_param("~width", 640)
        self.height = rospy.get_param("~height", 480)

        # --- OPTIMIZATION: Precompute Undistortion Maps ---
        # This eliminates the heavy matrix calculations during live frame processing
        rospy.loginfo("[PROCESSOR] Precomputing rectification maps to maximize FPS...")
        self.map_x, self.map_y = cv2.initUndistortRectifyMap(
            mtx, dist, None, newcameramtx, (self.width, self.height), cv2.CV_32FC1
        )

        # --- TEXT OVERLAY CONFIGURATION ---
        self.fontFace = cv2.FONT_HERSHEY_SIMPLEX
        self.fontScale = 1
        self.fontsize = 2
        (_, self.line_height), _ = cv2.getTextSize("example", self.fontFace, self.fontScale, self.fontsize)

        # --- ROS PUBLISHER ---
        self.publisher = rospy.Publisher('/camera/video_processed', CompressedImage, queue_size=1)

        # --- ROS SUBSCRIBER (Event-Driven Entrypoint) ---
        # Subscribes to the raw video feed and processes instantly upon arrival
        self.subscriber = rospy.Subscriber(
            '/camera/video_raw', CompressedImage, self.process_frame_callback, queue_size=1
        )
        
        rospy.loginfo("[PROCESSOR] Nodes online and listening.")

    def process_frame_callback(self, msg):
        try:
            # 1. High-Speed Decode
            np_arr = np.frombuffer(msg.data, np.uint8)
            img = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            if img is None:
                return

            # 2. Optimized Remap (Replaces the slow cv2.undistort)
            dst = cv2.remap(img, self.map_x, self.map_y, cv2.INTER_LINEAR)

            # 3. Apply Text Annotations
            cv2.putText(dst, "processed",
                        (4, self.line_height + 2), self.fontFace, self.fontScale,
                        (255, 255, 255), self.fontsize, cv2.LINE_AA)

            # 4. Outbound Compression Optimization
            # Clamping JPEG quality to 75 drastically drops encoding latency
            out_msg = CompressedImage()
            out_msg.header.stamp = rospy.Time.now()
            out_msg.format = "jpeg"
            
            success, encoded = cv2.imencode(".jpg", dst, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
            if success:
                out_msg.data = encoded.tobytes()
                self.publisher.publish(out_msg)

        except Exception as e:
            rospy.logerr("[PROCESSOR ERROR] Pipeline failed: %s", str(e))

if __name__ == '__main__':
    try:
        processor = HighFPSCameraProcessor()
        rospy.spin() # Keeps the node alive cleanly without using active CPU polling
    except rospy.ROSInterruptException:
        pass