"""Chỉ quản lý tiến trình navigation_mode.launch.py. CHỈ DÙNG TRONG MÔ PHỎNG; không phải bộ điều khiển an toàn."""
import os
import signal
import subprocess
import threading
import time
import math
import secrets
from pathlib import Path
import rclpy

from action_msgs.msg import GoalStatus, GoalStatusArray
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data


class AGVControlManager:
    CORE = ('slam_toolbox', 'planner_server', 'controller_server', 'bt_navigator',
            'velocity_smoother', 'collision_monitor')
    STACK = set(CORE) | {'behavior_server', 'waypoint_follower', 'smoother_server',
                         'docking_server', 'route_server', 'lifecycle_manager_navigation',
                         'lifecycle_manager_slam'}
    ACTIONS = ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints',
               'follow_path', 'dock_robot', 'undock_robot', 'spin', 'backup',
               'drive_on_heading', 'wait', 'follow_gps_waypoints', 'compute_and_track_route')

    def __init__(self, node, maps, operation_lock):
        self.node = node
        self.maps = maps
        self.lock = operation_lock
        self.enabled = os.environ.get('AGV_ENABLE_SIM_SWITCH') == '1'
        self.proc = None
        self.busy = False
        self.closing = threading.Event()
        self.message = 'Chờ chọn chế độ.'
        self.log_path = Path.home() / '.ros' / 'agv_dashboard_modes.log'
        self.states = {n: node.create_client(GetState, f'/{n}/get_state') for n in self.CORE}
        self.motion_lock = threading.Lock()
        self.odom_at = 0.0
        self.still_since = None
        self.last_cmd = 0.0
        self.goals = {}
        self.nav_lock = threading.RLock()
        self.nav_state = 'idle'
        self.nav_message = 'Chưa gửi goal từ web.'
        self.nav_handle = None
        self.nav_cancel_requested = False
        self.nav_distance = None
        self.pose_sent_at = 0.0
        self.nav_client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        self.initialpose_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.odom_sub = node.create_subscription(Odometry, '/odom', self._odom, qos_profile_sensor_data)
        self.cmd_sub = node.create_subscription(Twist, '/cmd_vel', self._cmd, qos_profile_sensor_data)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goal_subs = [node.create_subscription(GoalStatusArray, f'/{a}/_action/status',
                          lambda msg, a=a: self._goal(msg, a), qos) for a in self.ACTIONS]
        self.manual_lock = threading.RLock()
        self.manual_pub = None
        self.manual_token = None
        self.manual_stop_at = None
        self.manual_deadline = 0.0
        self.manual_seq = -1
        self.manual_cmd = (0.0, 0.0)
        self.manual_message = 'Chưa bật điều khiển tay.'
        self.manual_timer = node.create_timer(0.05, self._manual_tick,
                                               clock=Clock(clock_type=ClockType.STEADY_TIME))

    def manual_status(self):
        with self.manual_lock:
            return dict(armed=self.manual_token is not None, stopping=self.manual_stop_at is not None,
                        message=self.manual_message)

    def _manual_conflict(self):
        forbidden = self.STACK - {'slam_toolbox', 'lifecycle_manager_slam'}
        if any(ns == '/' and n in forbidden for n, ns in self.node.get_node_names_and_namespaces()):
            return True
        pubs = self.node.get_publishers_info_by_topic('/cmd_vel')
        return any(p.node_name != self.node.get_name() or p.node_namespace != self.node.get_namespace() for p in pubs)

    def manual_start(self):
        if not self.enabled or self.closing.is_set() or not self._alive():
            raise RuntimeError('Chỉ điều khiển Mapping trong Gazebo do Dashboard quản lý.')
        if not self.lock.acquire(blocking=False):
            raise RuntimeError('Đang điều khiển tay, lưu map hoặc chuyển chế độ.')
        keep_lock = False
        try:
            self._assert_stationary()
            if self.maps.slam_map_status()[0] != 'mapping' or not self._is_active('slam_toolbox'):
                raise RuntimeError('Chỉ bật điều khiển tay khi SLAM Mapping active.')
            if self._manual_conflict():
                raise RuntimeError('Còn Nav2 hoặc nguồn /cmd_vel khác. Đóng keyboard/RViz teleop trước.')
            with self.manual_lock:
                if self.closing.is_set():
                    raise RuntimeError('Dashboard đang dừng.')
                self.manual_pub = self.node.create_publisher(Twist, '/cmd_vel', 1)
                self.manual_token = secrets.token_hex(16)
                # Quá trình bắt tay ban đầu có thể bị trễ do HTTP hoặc trình duyệt; chỉ cho phép vận tốc bằng 0.
                self.manual_deadline = time.monotonic() + 2.0
                self.manual_seq = -1
                self.manual_cmd = (0.0, 0.0)
                self.manual_stop_at = None
                self.manual_message = 'Đã bật WASD (chỉ Gazebo Mapping).'
                keep_lock = True
                return dict(ok=True, token=self.manual_token, message=self.manual_message)
        finally:
            if not keep_lock:
                self.lock.release()

    def manual_command(self, body):
        with self.manual_lock:
            if self.manual_token is None or body.get('token') != self.manual_token:
                raise RuntimeError('Phiên điều khiển không còn hiệu lực: ' + self.manual_message)
            if time.monotonic() >= self.manual_deadline:
                self._manual_begin_stop('Hết hạn lệnh; đã yêu cầu dừng.')
                raise RuntimeError('Hết hạn lệnh. Bật lại khi xe đứng yên.')
            seq = body.get('seq')
            if type(seq) is not int or seq <= self.manual_seq:
                raise ValueError('Lệnh điều khiển cũ hoặc không hợp lệ.')
            key = body.get('key')
            speeds = {'w': (0.15, 0.0), 's': (-0.10, 0.0), 'a': (0.0, 0.5), 'd': (0.0, -0.5), '': (0.0, 0.0)}
            if not isinstance(key, str) or key not in speeds:
                raise ValueError('Phím không hợp lệ.')
            if self.manual_seq < 0 and key != '':
                raise ValueError('Lệnh đầu tiên phải là heartbeat trung tính.')
            self.manual_seq = seq
            self.manual_cmd = speeds[key]
            self.manual_deadline = time.monotonic() + 0.6
            return dict(ok=True)

    def _manual_begin_stop(self, message):
        # Hàm gọi đang giữ khóa manual_lock. Vô hiệu hóa mã phiên trước khi phát lệnh vận tốc bằng 0.
        self.manual_token = None
        self.manual_cmd = (0.0, 0.0)
        self.manual_message = message
        if self.manual_pub is not None and self.manual_stop_at is None:
            self.manual_stop_at = time.monotonic() + 0.25
            try:
                self.manual_pub.publish(Twist())
            except Exception as exc:
                self.node.get_logger().error('Không phát được lệnh dừng: ' + str(exc))

    def manual_stop(self, body):
        with self.manual_lock:
            if self.manual_token is not None and body.get('token') != self.manual_token:
                raise RuntimeError('Phiên điều khiển không khớp.')
            if self.manual_pub is not None and self.manual_token is not None:
                self._manual_begin_stop('Đã yêu cầu dừng điều khiển tay.')
            return dict(ok=True, message=self.manual_message)

    def _manual_finish(self):
        # Hàm gọi đang giữ khóa manual_lock và phiên điều khiển đang giữ operation_lock.
        pub = self.manual_pub
        if pub is None:
            return
        self.manual_pub = None
        self.manual_stop_at = None
        self.manual_token = None
        try:
            self.node.destroy_publisher(pub)
        finally:
            self.lock.release()

    def _manual_tick(self):
        with self.manual_lock:
            if self.manual_pub is None:
                return
            now = time.monotonic()
            try:
                if self.manual_stop_at is None:
                    with self.motion_lock:
                        fresh = now - self.odom_at < 0.5
                        active_goal = any(self.goals.values())
                    reason = None
                    if now >= self.manual_deadline:
                        reason = 'Watchdog: quá hạn heartbeat từ web.'
                    elif not fresh:
                        reason = 'Odometry /odom quá hạn 0,5 giây.'
                    elif active_goal:
                        reason = 'Phát hiện goal đang hoạt động.'
                    elif not self._alive() or self.closing.is_set():
                        reason = 'Launch Mapping đã dừng hoặc Dashboard đang đóng.'
                    elif self._manual_conflict():
                        reason = 'Phát hiện Nav2 hoặc publisher /cmd_vel khác.'
                    elif not self.node.get_publishers_info_by_topic('/clock'):
                        reason = 'Không có publisher /clock.'
                    if reason:
                        self._manual_begin_stop(reason)
                        self.node.get_logger().warning('WASD: ' + reason)
                msg = Twist()
                msg.linear.x, msg.angular.z = self.manual_cmd
                # Không gửi lệnh vận tốc khác 0 cho đến khi Gazebo phát hiện nút phát dữ liệu.
                if self.manual_pub.get_subscription_count() == 0:
                    msg = Twist()
                self.manual_pub.publish(msg)
            except Exception as exc:
                self._manual_begin_stop('Lỗi điều khiển tay: ' + str(exc))
            if self.manual_stop_at is not None and now >= self.manual_stop_at:
                self._manual_finish()

    def _odom(self, msg):
        v = msg.twist.twist.linear
        w = msg.twist.twist.angular
        now = time.monotonic()
        with self.motion_lock:
            if self.odom_at and now - self.odom_at > 0.5:
                self.still_since = None
            self.odom_at = now
            if math.hypot(v.x, v.y) < 0.015 and abs(w.z) < 0.03:
                if self.still_since is None:
                    self.still_since = now
            else:
                self.still_since = None

    def _cmd(self, msg):
        if math.hypot(msg.linear.x, msg.linear.y) > 0.001 or abs(msg.angular.z) > 0.001:
            with self.motion_lock:
                self.last_cmd = time.monotonic()

    def _goal(self, msg, action):
        active = {GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING}
        with self.motion_lock:
            self.goals[action] = any(g.status in active for g in msg.status_list)

    def _assert_stationary(self):
        with self.nav_lock:
            if self.nav_state in ('pending', 'active', 'canceling', 'uncertain'):
                raise RuntimeError('Goal web chưa kết thúc. Hủy và chờ kết quả trước.')
        if not self.node.get_publishers_info_by_topic('/clock'):
            raise RuntimeError('Không có /clock mô phỏng. Bản này không hỗ trợ xe thật.')
        now = time.monotonic()
        with self.motion_lock:
            if (now - self.odom_at > 0.5 or self.still_since is None or
                now - self.still_since < 1.0 or now - self.last_cmd < 1.0):
                raise RuntimeError('Cần odometry mới và xe đứng yên ít nhất 1 giây, không còn lệnh chạy.')
            active = [a for a, v in self.goals.items() if v]
        if active:
            raise RuntimeError('Hãy hủy goal đang chạy trước: ' + ', '.join(active))

    def _stack_present(self):
        return sorted(n for n, ns in self.node.get_node_names_and_namespaces()
                      if ns == '/' and n in self.STACK)

    def _alive(self):
        return self.proc is not None and self.proc.poll() is None

    def status(self):
        alive = self._alive()
        external = not alive and bool(self._stack_present()) and not self.busy
        msg = self.message
        if not self.enabled:
            msg = 'Chuyển chế độ bị khóa. Chạy Dashboard với AGV_ENABLE_SIM_SWITCH=1 trong Gazebo.'
        elif external:
            msg = 'SLAM/Nav2 đang chạy ngoài Dashboard. Dừng terminal navigation_mode.launch.py trước.'
        elif self.proc is not None and not alive and not self.busy:
            msg = f'Launch đã thoát (code {self.proc.returncode}). Kiểm tra {self.log_path}'
        return {'enabled': self.enabled, 'external': external, 'busy': self.busy,
                'managed': alive, 'message': msg}

    def _stop_owned(self):
        if self._alive():
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(timeout=20)
            except subprocess.TimeoutExpired as e:
                raise RuntimeError('Launch cũ chưa thoát. Không khởi động launch mới; kiểm tra log.') from e
        self.proc = None

    def _wait_graph_empty(self):
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            if self.closing.is_set():
                raise RuntimeError('Dashboard đang dừng.')
            if not self._stack_present():
                return
            time.sleep(0.3)
        raise RuntimeError('Vẫn còn node SLAM/Nav2 cũ: ' + ', '.join(self._stack_present()))

    def _is_active(self, name):
        client = self.states[name]
        if not client.wait_for_service(timeout_sec=0.15):
            return False
        future = client.call_async(GetState.Request())
        try:
            response = self.maps._wait_ros_future(future, 1.0)
            return response.current_state.id == State.PRIMARY_STATE_ACTIVE
        except Exception:
            if not future.done():
                future.cancel()
            return False

    def _wait_start(self, mode, prefix):
        deadline = time.monotonic() + 60
        expected = ('slam_toolbox',) if mode == 'mapping' else self.CORE
        while time.monotonic() < deadline:
            if self.closing.is_set():
                raise RuntimeError('Dashboard đang dừng.')
            if not self._alive():
                raise RuntimeError(f'Launch thoát sớm. Xem {self.log_path}')
            actual_mode, actual_map = self.maps.slam_map_status()
            if actual_mode == mode and (prefix is None or actual_map == str(prefix)):
                if all(self._is_active(n) for n in expected):
                    return
            time.sleep(0.5)
        raise TimeoutError(f'Chưa xác nhận được SLAM/Nav2 active. Xem {self.log_path}')

    def nav_status(self):
        with self.nav_lock:
            return dict(state=self.nav_state, message=self.nav_message, distance=self.nav_distance,
                        enabled=self.enabled, can_cancel=self.nav_state in ('pending','active','canceling','uncertain'))

    def _validate_target(self, body):
        if not self.enabled or self.closing.is_set() or not self._alive():
            raise RuntimeError('Chỉ điều khiển trong Gazebo do Dashboard quản lý.')
        if self.busy:
            raise RuntimeError('Đang chuyển chế độ.')
        try:
            x, y, yaw = (float(body[k]) for k in ('x','y','yaw'))
            revision = int(body['rev'])
        except (ValueError, TypeError, KeyError, OverflowError):
            raise ValueError('Tọa độ hoặc phiên bản bản đồ không hợp lệ.')
        if not all(math.isfinite(v) for v in (x,y,yaw)):
            raise ValueError('Tọa độ không hữu hạn.')
        self._assert_stationary()
        if self.maps.slam_map_status()[0] != 'localization':
            raise RuntimeError('Chỉ thực hiện trong Localization.')
        if not all(self._is_active(n) for n in self.CORE):
            raise RuntimeError('SLAM/Nav2/Collision Monitor chưa active.')
        import base64
        with self.node.live_lock:
            m = self.node.live_map
            scene = self.node.live_scene
            if (m is None or m['rev'] != revision or time.monotonic()-self.node.live_scene_at > 1.0
                    or scene.get('robot') is None or scene.get('scan') is None):
                raise RuntimeError('Map/TF/LiDAR chưa sẵn sàng hoặc map đã đổi. Chọn lại điểm.')
            co, si = math.cos(m['yaw']), math.sin(m['yaw'])
            dx, dy = x-m['x'], y-m['y']
            ix = math.floor((co*dx+si*dy)/m['resolution'])
            iy = math.floor((-si*dx+co*dy)/m['resolution'])
            if not (0 <= ix < m['width'] and 0 <= iy < m['height']):
                raise ValueError('Điểm nằm ngoài bản đồ.')
            if base64.b64decode(m['cells'])[iy*m['width']+ix] > 20:
                raise ValueError('Chỉ chọn ô trống trên bản đồ.')
        # Dùng dấu thời gian TF của mô phỏng, không dùng đồng hồ thực của Dashboard.
        t = self.node.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        return x, y, yaw, t.header.stamp

    def _feedback(self, msg):
        with self.nav_lock:
            if self.nav_state in ('active','canceling'):
                d = float(msg.feedback.distance_remaining)
                self.nav_distance = d if math.isfinite(d) else None

    def _goal_response(self, future):
        with self.nav_lock:
            try:
                handle = future.result()
                if not handle.accepted:
                    self.nav_state = 'rejected'
                    self.nav_message = 'Nav2 từ chối goal.'
                    return
                self.nav_handle = handle
                self.nav_state = 'active'
                self.nav_message = 'Nav2 đã chấp nhận goal.'
                handle.get_result_async().add_done_callback(self._nav_result)
                if self.nav_cancel_requested and self.nav_state == 'active':
                    self._request_cancel_locked()
            except Exception as exc:
                self.nav_state = 'uncertain'
                self.nav_message = 'Không xác nhận được goal: ' + str(exc) + '. Kiểm tra RViz.'

    def _nav_result(self, future):
        with self.nav_lock:
            try:
                result = future.result()
                states = {GoalStatus.STATUS_SUCCEEDED: ('succeeded','Đã đến đích.'),
                          GoalStatus.STATUS_CANCELED: ('canceled','Goal đã hủy.'),
                          GoalStatus.STATUS_ABORTED: ('aborted','Điều hướng thất bại.')}
                self.nav_state, self.nav_message = states.get(result.status, ('uncertain','Trạng thái kết thúc không xác định.'))
                if self.nav_state == 'aborted':
                    self.nav_message += ' Mã lỗi: ' + str(getattr(result.result,'error_code','?'))
                if self.nav_state != 'uncertain':
                    self.nav_handle = None
            except Exception as exc:
                self.nav_state = 'uncertain'
                self.nav_message = 'Mất phản hồi kết quả: ' + str(exc)

    def _cancel_response(self, future):
        with self.nav_lock:
            if self.nav_state != 'canceling':
                return
            try:
                if not future.result().goals_canceling:
                    self.nav_state = 'active'
                    self.nav_message = 'Chưa xác nhận hủy; kiểm tra trạng thái và thử lại.'
                else:
                    self.nav_message = 'Nav2 nhận yêu cầu hủy; đang chờ kết quả cuối.'
            except Exception as exc:
                self.nav_state = 'uncertain'
                self.nav_message = 'Không xác nhận hủy: ' + str(exc)

    def _request_cancel_locked(self):
        self.nav_state = 'canceling'
        self.nav_message = 'Đang yêu cầu hủy goal...'
        try:
            self.nav_handle.cancel_goal_async().add_done_callback(self._cancel_response)
        except Exception as exc:
            self.nav_state = 'uncertain'
            self.nav_message = 'Không gửi được hủy: ' + str(exc)

    def cancel_nav(self):
        with self.nav_lock:
            if not self.enabled:
                raise RuntimeError('Điều khiển bị khóa.')
            if self.nav_state == 'pending':
                self.nav_cancel_requested = True
                self.nav_message = 'Sẽ yêu cầu hủy ngay khi Nav2 phản hồi goal.'
            elif self.nav_state in ('active','canceling','uncertain') and self.nav_handle is not None:
                if self.nav_state != 'canceling': self._request_cancel_locked()
            elif self.nav_state == 'uncertain':
                raise RuntimeError('Không có goal handle. Kiểm tra và hủy trên RViz/Nav2.')
            else:
                raise RuntimeError('Không có goal do web gửi đang chạy.')
            return dict(ok=True,message=self.nav_message)

    def send_nav(self, body, initial=False):
        if not self.lock.acquire(blocking=False):
            raise RuntimeError('Đang lưu map hoặc chuyển chế độ.')
        try:
            x,y,yaw,stamp = self._validate_target(body)
            with self.nav_lock:
                if initial:
                    if self.initialpose_pub.get_subscription_count() == 0:
                        raise RuntimeError('Không có subscriber /initialpose.')
                    msg = PoseWithCovarianceStamped()
                    msg.header.frame_id = 'map'; msg.header.stamp = stamp
                    msg.pose.pose.position.x = x; msg.pose.pose.position.y = y
                    msg.pose.pose.orientation.z = math.sin(yaw/2); msg.pose.pose.orientation.w = math.cos(yaw/2)
                    msg.pose.covariance[0] = 0.25; msg.pose.covariance[7] = 0.25; msg.pose.covariance[35] = 0.0685
                    self.initialpose_pub.publish(msg)
                    self.pose_sent_at = time.monotonic()
                    return dict(ok=True,message='Đã phát /initialpose. Kiểm tra robot và LiDAR khớp bản đồ trước khi gửi goal.')
                if time.monotonic()-self.pose_sent_at < 2.0:
                    raise RuntimeError('Vừa đặt vị trí. Chờ định vị cập nhật.')
                if body.get('confirmed') is not True:
                    raise ValueError('Cần xác nhận vị trí robot đã khớp bản đồ.')
                if not self.nav_client.server_is_ready():
                    raise RuntimeError('Action /navigate_to_pose chưa sẵn sàng.')
                goal = NavigateToPose.Goal()
                goal.pose.header.frame_id = 'map'; goal.pose.header.stamp = stamp
                goal.pose.pose.position.x = x; goal.pose.pose.position.y = y
                goal.pose.pose.orientation.z = math.sin(yaw/2); goal.pose.pose.orientation.w = math.cos(yaw/2)
                goal.behavior_tree = ''
                self.nav_state = 'pending'; self.nav_handle = None; self.nav_cancel_requested = False; self.nav_distance = None
                self.nav_message = 'Đã gửi yêu cầu; chờ Nav2 chấp nhận.'
                try:
                    self.nav_client.send_goal_async(goal, feedback_callback=self._feedback).add_done_callback(self._goal_response)
                except Exception as exc:
                    self.nav_state = 'uncertain'; self.nav_message = str(exc)
                    raise RuntimeError('Không xác nhận được việc gửi goal; kiểm tra RViz.')
                return dict(ok=True,message=self.nav_message)
        finally:
            self.lock.release()

    def switch_mode(self, mode, name):
        if not self.enabled or self.closing.is_set():
            raise RuntimeError('Chỉ bật chức năng chuyển chế độ khi mô phỏng.')
        if mode not in ('mapping', 'localization'):
            raise ValueError('Chế độ không hợp lệ.')
        if not self.lock.acquire(blocking=False):
            raise RuntimeError('Đang lưu map hoặc chuyển chế độ khác.')
        self.busy = True
        launched = False
        try:
            if self.maps.pending_map_save is not None and not self.maps.pending_map_save.done():
                raise RuntimeError('SLAM vẫn đang lưu map.')
            prefix = self.maps.resolve_saved_map(name) if mode == 'localization' else None
            if not self._alive():
                if self._stack_present():
                    raise RuntimeError('Dừng launch SLAM/Nav2 ngoài Dashboard trước.')
                with self.motion_lock:
                    self.goals.clear()
            self._assert_stationary()
            initial_pose, pose_note = self.maps.initial_pose_for(prefix) if prefix is not None else (None, '')
            self.message = 'Đang dừng launch cũ...'
            self._stop_owned()
            self._wait_graph_empty()
            self.node.reset_live_view()  # Xóa dữ liệu bản đồ, LiDAR và đường đi đã lưu đệm từ phiên SLAM cũ.
            # Các mẫu trạng thái action cũ thuộc máy chủ cũ. Chỉ đặt lại khi các máy chủ đó đã biến mất khỏi đồ thị ROS.
            with self.motion_lock:
                self.goals.clear()
            self._assert_stationary()
            if self.closing.is_set():
                raise RuntimeError('Dashboard đang dừng.')
            args = ['ros2', 'launch', 'robot_description', 'navigation_mode.launch.py',
                    f"mapping:={'true' if mode == 'mapping' else 'false'}", 'use_sim_time:=true']
            if prefix is not None:
                args.append(f'map_file:={prefix}')
                if initial_pose is not None:
                    import json
                    args.append('initial_pose:=' + json.dumps(list(initial_pose), separators=(',', ':')))
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            self.message = 'Đang khởi động ' + mode + '...'
            with self.log_path.open('a', encoding='utf-8') as log:
                log.write('\n--- ' + time.strftime('%Y-%m-%d %H:%M:%S') + ' ' + mode + ' ---\n')
                log.flush()
                self.proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT,
                                             stdin=subprocess.DEVNULL, start_new_session=True)
                launched = True
            self._wait_start(mode, prefix)
            if initial_pose is not None:
                self.maps.verify_start_pose(initial_pose)
            if mode == 'mapping':
                self.message = 'Mapping đã active. Có thể quét map.'
            elif initial_pose is not None:
                x, y, yaw = initial_pose
                self.message = (f'Đã nạp {name}; Auto Initial Pose X={x:.3f}, Y={y:.3f}, '
                                f'Yaw={math.degrees(yaw):.1f}°. SLAM/Nav2 active; xác nhận LiDAR khớp map trước khi gửi goal.')
            else:
                self.message = f'Đã nạp {name}; SLAM/Nav2 active. ' + pose_note
            return {'ok': True, 'message': self.message, 'initial_pose': initial_pose}
        except Exception as e:
            self.message = str(e)
            if launched:
                try:
                    self._stop_owned()
                except Exception as stop_error:
                    self.message += ' | ' + str(stop_error)
            raise
        finally:
            self.busy = False
            self.lock.release()

    def close(self):
        self.closing.set()
        with self.manual_lock:
            if self.manual_pub is not None:
                self._manual_begin_stop('Dashboard đang dừng.')
                self._manual_finish()
        # Yêu cầu HTTP chuyển chế độ có thể chưa kết thúc. Không khởi chạy tiến trình thay thế khi đang tắt hệ thống.
        if self.lock.acquire(timeout=30):
            try:
                self._stop_owned()
            except Exception as e:
                self.node.get_logger().error(str(e))
            finally:
                self.lock.release()
        else:
            self.node.get_logger().error('Manager còn bận khi dừng Dashboard; kiểm tra launch cũ.')
