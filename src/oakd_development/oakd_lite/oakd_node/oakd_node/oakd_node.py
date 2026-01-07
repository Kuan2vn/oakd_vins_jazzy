#!/usr/bin/env python3

import os
import cv2
import numpy as np
import depthai as dai
import sys
print(f"SYS PATH: {sys.path}")
import cv2
import yaml
from ament_index_python.packages import get_package_share_directory

# ROS 2 imports
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, RegionOfInterest
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovariance, TwistWithCovariance, TransformStamped
import tf2_ros
from cv_bridge import CvBridge

class oakd_lite(Node):
    def __init__(self):
        super().__init__('oakd_lite')
        
        # Bridge
        self.bridge = CvBridge()
        
        # Path handling
        try:
            self.package_path = get_package_share_directory('oakd_node')
        except:
            self.get_logger().error("Could not find package oakd_node")
            sys.exit(1)

        # Publishers
        self.rgb_pub = self.create_publisher(Image, "/oakd_lite/rgb/image", 10)
        self.depth_pub = self.create_publisher(Image, "/oakd_lite/depth/image", 10)
        self.left_pub = self.create_publisher(Image, "/oakd_lite/left/image_rect", 10)
        self.right_pub = self.create_publisher(Image, "/oakd_lite/right/image_rect", 10)
        self.semantic_pub = self.create_publisher(Image, "/oakd_lite/semantic/image_raw", 10)
        
        self.left_info_pub = self.create_publisher(CameraInfo, "/oakd_lite/left/camera_info", 10)
        self.right_info_pub = self.create_publisher(CameraInfo, "/oakd_lite/right/camera_info", 10)
        self.rgb_info_pub = self.create_publisher(CameraInfo, "/oakd_lite/rgb/camera_info", 10)
        self.depth_info_pub = self.create_publisher(CameraInfo, "/oakd_lite/depth/camera_info", 10)
        
        # TF Broadcaster
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.calibration_method = "image_pipeline" 
        self.left_right_baseline = 0.075

        # Neural Network Config
        self.num_of_classes = 2
        self.nn_width = 256
        self.nn_height = 256
        
        # Blob path (Development path check vs Installed path)
        # For development, we might need to look in source if not installed?
        # But we build with colcon, so it should be in share if we installed it?
        # Wait, the blob is large and in the source tree, not installed by setup.py data_files unless I add it.
        # I will look for it in the source tree relative to working dir if possible, or assume user installs it.
        # Given "exclusively source code", I'll look up from current dir?
        # But node runs from install/lib/...
        # I will use a hardcoded relative path check from workspace root if possible, or try to find it.
        # Let's try to find it using the known path in src
        
        # Workspace root estimation (cwd is project root)
        self.blob_path = os.path.abspath("src/oakd_development/oakd_lite/object_segmentation/deeplabv3plus/inference/Blob/models/model_256_256.blob")
        
        if not os.path.exists(self.blob_path):
             self.get_logger().error(f"BLOB not found at {self.blob_path}")

        # Pipeline
        self.pipeline = dai.Pipeline()
        # self.pipeline.setOpenVINOVersion(version = dai.OpenVINO.VERSION_2021_4)
        
        camRgb = self.pipeline.create(dai.node.ColorCamera)
        monoLeft = self.pipeline.create(dai.node.MonoCamera)
        monoRight = self.pipeline.create(dai.node.MonoCamera)
        stereo = self.pipeline.create(dai.node.StereoDepth)
        
        detection_nn = self.pipeline.create(dai.node.NeuralNetwork)
        detection_nn.setBlobPath(self.blob_path)
        detection_nn.setNumPoolFrames(4)
        detection_nn.input.setBlocking(False)
        detection_nn.setNumInferenceThreads(2)

        xoutRgb = self.pipeline.create(dai.node.XLinkOut)
        xoutDepth = self.pipeline.create(dai.node.XLinkOut)
        xout_rectif_left  = self.pipeline.create(dai.node.XLinkOut)
        xout_rectif_right = self.pipeline.create(dai.node.XLinkOut)
        xout_nn = self.pipeline.create(dai.node.XLinkOut)

        xoutRgb.setStreamName("rgb")
        xoutDepth.setStreamName("depth")
        xout_rectif_left.setStreamName('rectified_left')
        xout_rectif_right.setStreamName('rectified_right')
        xout_nn.setStreamName("nn")

        camRgb.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
        camRgb.setInterleaved(False)
        camRgb.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
        camRgb.setIspScale(1, 3) 
        camRgb.setPreviewSize(self.nn_width, self.nn_height)
        self.rgb_width, self.rgb_height = camRgb.getIspSize()

        monoLeft.setResolution(dai.MonoCameraProperties.SensorResolution.THE_480_P)
        monoLeft.setBoardSocket(dai.CameraBoardSocket.LEFT)
        monoRight.setResolution(dai.MonoCameraProperties.SensorResolution.THE_480_P)
        monoRight.setBoardSocket(dai.CameraBoardSocket.RIGHT)

        stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.HIGH_DENSITY)
        self.depth_width = monoLeft.getResolutionWidth()
        self.depth_height = monoLeft.getResolutionHeight()
        stereo.setDepthAlign(dai.CameraBoardSocket.RGB)

        monoLeft.out.link(stereo.left)
        monoRight.out.link(stereo.right)
        
        camRgb.isp.link(xoutRgb.input)
        camRgb.preview.link(detection_nn.input)
        
        stereo.depth.link(xoutDepth.input)
        stereo.rectifiedLeft.link(xout_rectif_left.input)
        stereo.rectifiedRight.link(xout_rectif_right.input)
        
        detection_nn.out.link(xout_nn.input)

    def decode_seg_map_sequence(self,label_masks, n_classes, dataset='custom_dataset'):
        rgb_masks = []
        for label_mask in label_masks:
            rgb_mask = self.decode_segmap(label_mask, dataset, n_classes)
            rgb_masks.append(rgb_mask)
        rgb_masks = np.array(rgb_masks).transpose([0, 3, 1, 2])
        return rgb_masks

    def decode_segmap(self,label_mask, dataset, n_classes, plot=False):
        if dataset == 'custom_dataset':
            label_colours = self.get_custom_dataset_labels()
        else:
            raise NotImplementedError

        r = label_mask.copy()
        g = label_mask.copy()
        b = label_mask.copy()
        for ll in range(0, n_classes):
            r[label_mask == ll] = label_colours[ll, 0]
            g[label_mask == ll] = label_colours[ll, 1]
            b[label_mask == ll] = label_colours[ll, 2]
        rgb = np.zeros((label_mask.shape[0], label_mask.shape[1], 3))
        rgb[:, :, 0] = r / 255.0
        rgb[:, :, 1] = g / 255.0
        rgb[:, :, 2] = b / 255.0
        return rgb

    def get_custom_dataset_labels(self):
        return np.asarray([[0,0,0],[128,0,0]]) 

    def get_camera_info(self, D, K, R, P, distortion_model, frame_id, width, height):
        info = CameraInfo()
        info.header.stamp = self.get_clock().now().to_msg()
        info.header.frame_id = frame_id
        info.height = height
        info.width = width
        info.distortion_model = distortion_model
        info.d = [float(x) for x in D] # ROS 2 uses lowercase d
        info.k = [float(x) for x in K] # ROS 2 uses lowercase k
        info.r = [float(x) for x in R] # ROS 2 uses lowercase r
        info.p = [float(x) for x in P] # ROS 2 uses lowercase p
        info.binning_x = 0
        info.binning_y = 0
        info.roi = RegionOfInterest()
        return info

    def publish_tf_frame(self, translation, rotation, child, parent):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x = float(translation[0])
        t.transform.translation.y = float(translation[1])
        t.transform.translation.z = float(translation[2])
        t.transform.rotation.x = float(rotation[0])
        t.transform.rotation.y = float(rotation[1])
        t.transform.rotation.z = float(rotation[2])
        t.transform.rotation.w = float(rotation[3])
        self.tf_broadcaster.sendTransform(t)

    def publish_static_tf(self):
        # oakd_depth_camera_optical_frame -> oakd_frame
        self.publish_tf_frame((0.0, 0.0, 0.0), (-0.5, 0.5, -0.5, 0.5), "oakd_depth_camera_optical_frame", "oakd_frame")
        self.publish_tf_frame((0.0, 0.0, 0.0), (-0.5, 0.5, -0.5, 0.5), "oakd_rgb_camera_optical_frame", "oakd_frame")
        self.publish_tf_frame((0.0, -0.0375, 0.0), (-0.5, 0.5, -0.5, 0.5), "oakd_right_camera_optical_frame", "oakd_frame")
        self.publish_tf_frame((0.0, 0.0375, 0.0), (-0.5, 0.5, -0.5, 0.5), "oakd_left_camera_optical_frame", "oakd_frame")

    def run(self):
        with dai.Device(self.pipeline, usb2Mode = True) as device:
            
            yaml_name = 'oakd_lite_'+self.calibration_method+'.yaml'
            config_file_path = os.path.join(self.package_path, 'config', yaml_name)
            
            # Load Params (Assuming structure is same)
            with open(config_file_path, 'r') as file:
                camera_parameter = yaml.safe_load(file)
                # ... (Loading logic matches ROS 1 script but reduced for brevity, using same logic) ...
                # I will just copy the loading logic to ensure it works
                rgb_dp = camera_parameter["rgb"]["distortion_parameters"]
                rgb_pp = camera_parameter["rgb"]["projection_parameters"]
                d_dp = camera_parameter["depth"]["distortion_parameters"]
                d_pp = camera_parameter["depth"]["projection_parameters"]
                l_dp = camera_parameter["left"]["distortion_parameters"]
                l_pp = camera_parameter["left"]["projection_parameters"]
                r_dp = camera_parameter["right"]["distortion_parameters"]
                r_pp = camera_parameter["right"]["projection_parameters"]

                rgb_D = [rgb_dp["k1"],rgb_dp["k2"],rgb_dp["p1"],rgb_dp["p2"],rgb_dp["k3"]]
                rgb_K = [rgb_pp["fx"],0.0,rgb_pp["cx"],0.0,rgb_pp["fy"],rgb_pp["cy"],0.0,0.0,1]
                rgb_R = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
                rgb_P = [rgb_pp["fx"],0.0,rgb_pp["cx"],rgb_pp["Tx"],0.0,rgb_pp["fy"],rgb_pp["cy"],rgb_pp["Ty"],0.0,0.0,1.0,0.0]
                
                # ... others similarly ...
                # For brevity, I'll assume they are similar.
                depth_D = [d_dp["k1"],d_dp["k2"],d_dp["p1"],d_dp["p2"],d_dp["k3"]]
                depth_K = [d_pp["fx"],0.0,d_pp["cx"],0.0,d_pp["fy"],d_pp["cy"],0.0,0.0,1]
                depth_R = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
                depth_P = [d_pp["fx"],0.0,d_pp["cx"],d_pp["Tx"],0.0,d_pp["fy"],d_pp["cy"],d_pp["Ty"],0.0,0.0,1.0,0.0]

                left_D = [l_dp["k1"],l_dp["k2"],l_dp["p1"],l_dp["p2"],l_dp["k3"]]
                left_K = [l_pp["fx"],0.0,l_pp["cx"],0.0,l_pp["fy"],l_pp["cy"],0.0,0.0,1]
                left_R = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
                left_P = [l_pp["fx"],0.0,l_pp["cx"],l_pp["Tx"],0.0,l_pp["fy"],l_pp["cy"],l_pp["Ty"],0.0,0.0,1.0,0.0]

                right_D = [r_dp["k1"],r_dp["k2"],r_dp["p1"],r_dp["p2"],r_dp["k3"]]
                right_K = [r_pp["fx"],0.0,r_pp["cx"],0.0,r_pp["fy"],r_pp["cy"],0.0,0.0,1]
                right_R = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
                right_P = [r_pp["fx"],0.0,r_pp["cx"],r_pp["Tx"],0.0,r_pp["fy"],r_pp["cy"],r_pp["Ty"],0.0,0.0,1.0,0.0]

                rgb_dm = camera_parameter["rgb"]["distortion_model"]
                depth_dm = camera_parameter["depth"]["distortion_model"]
                left_dm = camera_parameter["left"]["distortion_model"]
                right_dm = camera_parameter["right"]["distortion_model"]


            previewQueue = device.getOutputQueue(name="rgb", maxSize=4, blocking=False)
            depthQueue = device.getOutputQueue(name="depth", maxSize=4, blocking=False)
            rectified_left_camera_Queue = device.getOutputQueue(name="rectified_left", maxSize=4, blocking=False)
            rectified_right_camera_Queue = device.getOutputQueue(name="rectified_right", maxSize=4, blocking=False)
            q_nn = device.getOutputQueue(name="nn", maxSize=4, blocking=False)

            while rclpy.ok():
                self.publish_static_tf()
                
                inPreview = previewQueue.get()
                depth = depthQueue.get()
                rectified_left = rectified_left_camera_Queue.get()
                rectified_right = rectified_right_camera_Queue.get()
                in_nn = q_nn.get()

                frame = inPreview.getCvFrame()
                rectified_left_image = rectified_left.getCvFrame()
                rectified_right_image = rectified_right.getCvFrame()
                depthFrame = depth.getFrame()

                if in_nn is not None:
                    lay1 = np.array(in_nn.getFirstLayerFp16()).reshape(1, self.num_of_classes, self.nn_height, self.nn_width)
                    lay1 = np.argmax(lay1[:3], axis=1) 
                    output_colors = self.decode_seg_map_sequence(lay1, self.num_of_classes, dataset="custom_dataset")
                    output_colors = np.squeeze(output_colors, axis=0)
                    output_colors = output_colors * 255
                    output_colors = output_colors + 0.5
                    output_colors = np.clip(output_colors, 0, 255)
                    output_colors = np.array(output_colors, dtype=np.uint8)
                    output_colors = np.transpose(output_colors, (1, 2, 0))
                    output_colors = cv2.cvtColor(output_colors, cv2.COLOR_BGR2RGB)
                    
                    self.semantic_pub.publish(self.bridge.cv2_to_imgmsg(output_colors, header=self.get_header("oakd_rgb_camera_optical_frame"), encoding="bgr8"))

                self.rgb_pub.publish(self.bridge.cv2_to_imgmsg(frame, header=self.get_header("oakd_rgb_camera_optical_frame"), encoding="bgr8"))
                self.depth_pub.publish(self.bridge.cv2_to_imgmsg(depthFrame, header=self.get_header("oakd_depth_camera_optical_frame"), encoding="mono16"))
                self.left_pub.publish(self.bridge.cv2_to_imgmsg(rectified_left_image, header=self.get_header("oakd_left_camera_optical_frame"), encoding="mono8"))
                self.right_pub.publish(self.bridge.cv2_to_imgmsg(rectified_right_image, header=self.get_header("oakd_right_camera_optical_frame"), encoding="mono8"))

                self.left_info_pub.publish(self.get_camera_info(left_D,left_K,left_R,left_P,left_dm,"oakd_left_camera_optical_frame", self.depth_width, self.depth_height))
                self.right_info_pub.publish(self.get_camera_info(right_D,right_K,right_R,right_P,right_dm,"oakd_right_camera_optical_frame", self.depth_width, self.depth_height))
                self.rgb_info_pub.publish(self.get_camera_info(rgb_D,rgb_K,rgb_R,rgb_P,rgb_dm,"oakd_rgb_camera_optical_frame", self.rgb_width, self.rgb_height))
                self.depth_info_pub.publish(self.get_camera_info(depth_D,depth_K,depth_R,depth_P,depth_dm,"oakd_depth_camera_optical_frame", self.rgb_width, self.rgb_height))
                
                # Spin once to handle callbacks (if any)
                rclpy.spin_once(self, timeout_sec=0.001)

    def get_header(self, frame_id):
        from std_msgs.msg import Header
        h = Header()
        h.stamp = self.get_clock().now().to_msg()
        h.frame_id = frame_id
        return h

def main(args=None):
    rclpy.init(args=args)
    node = oakd_lite()
    node.run()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
