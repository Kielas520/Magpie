import time
import uuid

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from magpie_interfaces.srv import StartTracking, StopTracking
from magpie_interfaces.msg import TrackingResult
from tracking_pkg.core.ostrack_tracker import OSTrackModel


class TrackingNode(Node):
    def __init__(self):
        super().__init__('tracking_node')

        self.declare_parameter('update_rate', 30.0)
        update_rate = self.get_parameter('update_rate').value

        self.declare_parameter('ostrack_config', 'vitb_256_mae_ce_32x4_ep300')
        self.declare_parameter('ostrack_checkpoint', '')
        self.declare_parameter('ostrack_device', 'cuda')
        self.declare_parameter('use_fp16', False)
        self.declare_parameter('use_compile', False)

        self.ostrack_config = self.get_parameter('ostrack_config').value
        self.ostrack_checkpoint = self.get_parameter('ostrack_checkpoint').value
        self.ostrack_device = self.get_parameter('ostrack_device').value
        self.use_fp16 = self.get_parameter('use_fp16').value
        self.use_compile = self.get_parameter('use_compile').value

        self.ostrack_model = OSTrackModel(
            config=self.ostrack_config,
            checkpoint=self.ostrack_checkpoint,
            device=self.ostrack_device,
            use_fp16=self.use_fp16,
            use_compile=self.use_compile,
        )
        self.get_logger().info(
            f'OSTrack model loaded: config={self.ostrack_config}, '
            f'device={self.ostrack_device}, fp16={self.use_fp16}, '
            f'compile={self.use_compile}'
        )

        self.bridge = CvBridge()
        self.latest_frame = None
        # 支持多对象：session_id -> {'tracker': _OSTrackSession, 'object_name': str}
        self._sessions = {}

        # Subscriber: camera image
        self.image_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self._image_callback,
            1
        )

        # Services
        self.start_srv = self.create_service(
            StartTracking, '/tracking/start', self._start_callback
        )
        self.stop_srv = self.create_service(
            StopTracking, '/tracking/stop', self._stop_callback
        )

        # Publishers
        self.result_pub = self.create_publisher(TrackingResult, '/tracking/result', 10)
        self.debug_image_pub = self.create_publisher(Image, '/tracking/debug_image', 1)

        # Timer for tracking updates
        period = 1.0 / update_rate
        self.timer = self.create_timer(period, self._timer_callback)

        # Timing stats
        self._frame_count = 0
        self._total_track_time = 0.0
        self._log_interval = 100  # log timing every N frames

        self.get_logger().info(
            f'TrackingNode started (local OSTrack + batch), rate={update_rate}Hz'
        )

    def _image_callback(self, msg):
        self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def _start_callback(self, request, response):
        self._sessions.clear()

        try:
            frame = self.bridge.imgmsg_to_cv2(request.frame, desired_encoding='bgr8')
        except Exception as e:
            response.success = False
            response.session_ids = []
            response.message = f'Failed to decode frame: {e}'
            return response

        names = list(request.object_names) if request.object_names else []
        bboxes_raw = list(request.bboxes) if request.bboxes else []
        n = len(names)
        if n == 0 or len(bboxes_raw) != 4 * n:
            response.success = False
            response.session_ids = []
            response.message = (
                f'object_names length ({n}) and bboxes length ({len(bboxes_raw)}) '
                f'must satisfy bboxes.length == 4 * object_names.length'
            )
            return response

        session_ids_out = []
        for i in range(n):
            obj_name = names[i]
            bbox_raw = bboxes_raw[4 * i : 4 * i + 4]
            bbox_pixel = tuple(int(v) for v in bbox_raw)
            try:
                tracker = self.ostrack_model.create_session()
                tracker.init(frame, bbox_pixel)
                session_id = uuid.uuid4().hex[:8]
                self._sessions[session_id] = {
                    'tracker': tracker,
                    'object_name': obj_name,
                }
                session_ids_out.append(session_id)
            except Exception as e:
                self.get_logger().error(f'Failed to init tracker for {obj_name}: {e}')
                response.success = False
                response.session_ids = list(session_ids_out)
                response.message = f'Partial failure at object {i} ({obj_name}): {e}'
                return response

        self.get_logger().info(
            f'StartTracking: {n} object(s), session_ids={session_ids_out}'
        )
        response.success = True
        response.session_ids = session_ids_out
        response.message = 'Tracking started'
        return response

    def _stop_callback(self, request, response):
        if not self._sessions:
            response.success = True
            response.message = 'No active tracking session (already stopped)'
            return response

        sid = (request.session_id or '').strip()
        if sid and sid in self._sessions:
            del self._sessions[sid]
            response.success = True
            response.message = f'Tracking stopped: session={sid}'
            self.get_logger().info(response.message)
        elif sid:
            response.success = True
            response.message = f'Session {sid} not found, no-op'
        else:
            self._sessions.clear()
            response.success = True
            response.message = 'All tracking sessions stopped'
            self.get_logger().info(response.message)
        return response

    def _timer_callback(self):
        if self.latest_frame is None:
            return

        if not self._sessions:
            return

        # ---- Batch track all objects in one forward pass ----
        t_start = time.perf_counter()

        sessions_list = [data['tracker'] for data in self._sessions.values()]
        results = self.ostrack_model.track_batch(self.latest_frame, sessions_list)

        t_end = time.perf_counter()
        elapsed_ms = (t_end - t_start) * 1000.0

        # Timing statistics
        self._frame_count += 1
        self._total_track_time += elapsed_ms
        if self._frame_count % self._log_interval == 0:
            avg_ms = self._total_track_time / self._frame_count
            n_objs = len(sessions_list)
            self.get_logger().info(
                f'Batch tracking: {n_objs} objects, '
                f'avg {avg_ms:.1f} ms/frame over {self._frame_count} frames '
                f'(target: {1000.0 / 30.0:.0f} ms @ 30 fps)'
            )

        # ---- Publish results ----
        debug_frame = None
        if self.debug_image_pub.get_subscription_count() > 0:
            debug_frame = self.latest_frame.copy()
        base_stamp = self.get_clock().now().to_msg()

        for idx, (session_id, data) in enumerate(self._sessions.items()):
            object_name = data['object_name']
            success, bbox = results[idx]

            msg = TrackingResult()
            msg.header.stamp.sec = base_stamp.sec
            msg.header.stamp.nanosec = base_stamp.nanosec + idx
            msg.session_id = session_id
            msg.object_name = object_name
            msg.tracking_success = success

            if success and bbox is not None:
                x, y, w, h = [int(v) for v in bbox]
                msg.bbox.center.position.x = float(x + w / 2.0)
                msg.bbox.center.position.y = float(y + h / 2.0)
                msg.bbox.center.theta = 0.0
                msg.bbox.size_x = float(w)
                msg.bbox.size_y = float(h)
                if debug_frame is not None:
                    cv2.rectangle(debug_frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                    label = object_name if object_name else 'tracking'
                    cv2.putText(debug_frame, label, (x, y - 8),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            else:
                msg.bbox.center.position.x = 0.0
                msg.bbox.center.position.y = 0.0
                msg.bbox.center.theta = 0.0
                msg.bbox.size_x = 0.0
                msg.bbox.size_y = 0.0
                if debug_frame is not None:
                    cv2.putText(debug_frame, f'{object_name}:lost', (10, 30 + idx * 22),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

            self.result_pub.publish(msg)

        if debug_frame is not None:
            debug_msg = self.bridge.cv2_to_imgmsg(debug_frame, encoding='bgr8')
            debug_msg.header.stamp = base_stamp
            self.debug_image_pub.publish(debug_msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrackingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
