"""Expose the pinned COCO detector through standard vision_msgs, without tracking IDs."""
import math
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from yolo_msgs.msg import DetectionArray

from pose_planar import POSE_TOPIC


class Adapter(Node):
    def __init__(self):
        super().__init__('person_detection_adapter', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.minimum_score = self.declare_parameter('minimum_score', .25).value
        self.output = self.create_publisher(Detection2DArray, '/perception/people/detections2d', 10)
        self.pose_output = (self.create_publisher(DetectionArray, POSE_TOPIC, 10)
                            if self.declare_parameter('publish_pose', False).value else None)
        self.input = self.create_subscription(DetectionArray, '/yolo/oakd/detections', self.receive, 10)

    def receive(self, msg):
        result = Detection2DArray()
        result.header = msg.header
        pose_result = DetectionArray(header=msg.header) if self.pose_output is not None else None
        for item in msg.detections:
            if item.class_id != 0 or item.class_name != 'person' or item.score < self.minimum_score:
                continue
            source = item.bbox
            values = [source.center.position.x, source.center.position.y, source.size.x, source.size.y, item.score]
            if not all(math.isfinite(v) for v in values) or source.size.x <= 0 or source.size.y <= 0:
                continue
            detection = Detection2D()
            detection.header = msg.header
            detection.bbox.center.position.x = source.center.position.x
            detection.bbox.center.position.y = source.center.position.y
            detection.bbox.size_x = source.size.x
            detection.bbox.size_y = source.size.y
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = 'person'
            hypothesis.hypothesis.score = item.score
            detection.results.append(hypothesis)
            result.detections.append(detection)
            if pose_result is not None:
                pose_result.detections.append(item)
        self.output.publish(result)
        if pose_result is not None:
            self.pose_output.publish(pose_result)


if __name__ == '__main__':
    rclpy.init()
    node = Adapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
