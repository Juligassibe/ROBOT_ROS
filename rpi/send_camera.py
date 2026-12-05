import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

import sensor_msgs.msg
from cv_bridge import CvBridge  # To convert to OpenCV image
import cv2


# Chaque image est publiée deux fois :
#  - brute (Image) sur camera/src_frame : pour tracking.py, qui tourne sur le RPI (ne passe pas par le wifi)
#  - en JPEG (CompressedImage) sur camera/src_frame/compressed : pour l'IHM du PC (~15 fois plus léger)
QUALITE_JPEG = 80   # 0-100 : plus bas = plus léger mais image moins nette


class CameraPublisher(Node):
    def __init__(self):
        super().__init__('rpi_node')

        self.br = CvBridge()
        self.frame_rate = 30  # Max frame rate in Hz
        self.publish_interval = 1  # Publish every Nth frame (1 = toutes les images)

        # Configure QoS for the publisher
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.publisher_src_frame = self.create_publisher(
            sensor_msgs.msg.Image, 'camera/src_frame', qos_profile
        )
        self.publisher_jpeg = self.create_publisher(
            sensor_msgs.msg.CompressedImage, 'camera/src_frame/compressed', qos_profile
        )

        self.i = 0  # Count iterations in the main loop

        # Initialize the video device
        self.cam = cv2.VideoCapture(0)
        if not self.cam.isOpened():
            self.get_logger().error("Failed to open the camera.")
            raise RuntimeError("Camera initialization failed.")

        # Set camera properties
        self.cam.set(cv2.CAP_PROP_FRAME_WIDTH, 320)  # Adjust resolution
        self.cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
        # self.cam.set(cv2.CAP_PROP_FPS, 60)  # Adjust FPS if supported by the device

    def loop(self):
        try:
            while rclpy.ok():
                start_time = time.perf_counter()

                self.i += 1

                # Image capture
                success, frame = self.cam.read()
                if not success:
                    self.get_logger().warning("Failed to grab frame. Skipping...")
                    continue

                # Publish every Nth frame
                if self.i % self.publish_interval == 0:
                    heure = self.get_clock().now().to_msg()   # heure de la capture

                    # 1) image brute (pour tracking.py sur le RPI)
                    rgb_frame = frame #rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                    ros_image = self.br.cv2_to_imgmsg(rgb_frame, encoding="rgb8")
                    ros_image.header.stamp = heure
                    self.publisher_src_frame.publish(ros_image)

                    # 2) même image compressée en JPEG (pour l'IHM)
                    ok, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, QUALITE_JPEG])
                    if ok:
                        msg_jpeg = sensor_msgs.msg.CompressedImage()
                        msg_jpeg.header.stamp = heure
                        msg_jpeg.format = 'jpeg'
                        msg_jpeg.data = jpeg.tobytes()
                        self.publisher_jpeg.publish(msg_jpeg)

                # Maintain desired frame rate
                elapsed_time = time.perf_counter() - start_time
                sleep_time = max(0, (1 / self.frame_rate) - elapsed_time)
                if sleep_time > 0:
                    time.sleep(sleep_time)

        except Exception as e:
            self.get_logger().error(f"An error occurred: {e}")
        finally:
            # Release camera resource when exiting
            self.cam.release()
            self.get_logger().info("Camera released.")

    def destroy(self):
        """Cleanup resources explicitly."""
        self.cam.release()
        self.destroy_node()


def main(args=None):
    rclpy.init(args=args)

    camera_publisher = CameraPublisher()

    # Starts the loop in a thread because rclpy.spin is blocking
    loop_thread = threading.Thread(target=camera_publisher.loop)
    loop_thread.start()

    try:
        rclpy.spin(camera_publisher)
    except KeyboardInterrupt:
        pass
    finally:
        camera_publisher.destroy()
        rclpy.shutdown()
        loop_thread.join()


if __name__ == '__main__':
    main()
