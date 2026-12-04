"""Expose the pinned COCO detector through standard vision_msgs, without tracking IDs."""
import math
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from yolo_msgs.msg import DetectionArray


MINIMUM_PERSON_SCORE = .25


def person_detections(message, minimum_score=MINIMUM_PERSON_SCORE):
    """Keep the same people and order for standard detections and pose depth."""
    for item in message.detections:
        if item.class_id != 0 or item.class_name != 'person' or item.score < minimum_score:
            continue
        box = item.bbox
        values = [box.center.position.x, box.center.position.y, box.size.x, box.size.y, item.score]
        if all(math.isfinite(value) for value in values) and box.size.x > 0 and box.size.y > 0:
            yield item


class Adapter(Node):
    def __init__(self):
        super().__init__('person_detection_adapter', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.minimum_score = self.declare_parameter('minimum_score', MINIMUM_PERSON_SCORE).value
        self.output = self.create_publisher(Detection2DArray, '/perception/people/detections2d', 10)
        self.input = self.create_subscription(DetectionArray, '/yolo/oakd/detections', self.receive, 10)

    def receive(self, msg):
        result = Detection2DArray()
        result.header = msg.header
        for item in person_detections(msg, self.minimum_score):
            source = item.bbox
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
        self.output.publish(result)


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
