"""Own only navigation_mode.launch.py. SIMULATION ONLY; not a safety controller."""
import os
import signal
import subprocess
import threading
import time
import math
from pathlib import Path

from action_msgs.msg import GoalStatus, GoalStatusArray
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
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
        self.odom_sub = node.create_subscription(Odometry, '/odom', self._odom, qos_profile_sensor_data)
        self.cmd_sub = node.create_subscription(Twist, '/cmd_vel', self._cmd, qos_profile_sensor_data)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goal_subs = [node.create_subscription(GoalStatusArray, f'/{a}/_action/status',
                          lambda msg, a=a: self._goal(msg, a), qos) for a in self.ACTIONS]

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
            self.message = 'Đang dừng launch cũ...'
            self._stop_owned()
            self._wait_graph_empty()
            # Old action status samples belong to old servers. Only reset after graph is empty.
            with self.motion_lock:
                self.goals.clear()
            self._assert_stationary()
            if self.closing.is_set():
                raise RuntimeError('Dashboard đang dừng.')
            args = ['ros2', 'launch', 'robot_description', 'navigation_mode.launch.py',
                    f"mapping:={'true' if mode == 'mapping' else 'false'}", 'use_sim_time:=true']
            if prefix is not None:
                args.append(f'map_file:={prefix}')
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            self.message = 'Đang khởi động ' + mode + '...'
            with self.log_path.open('a', encoding='utf-8') as log:
                log.write('\n--- ' + time.strftime('%Y-%m-%d %H:%M:%S') + ' ' + mode + ' ---\n')
                log.flush()
                self.proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT,
                                             stdin=subprocess.DEVNULL, start_new_session=True)
                launched = True
            self._wait_start(mode, prefix)
            self.message = ('Mapping đã active. Có thể quét map.' if mode == 'mapping' else
                            f'Đã nạp cấu hình {name}; SLAM/Nav2 active. Kiểm tra định vị trên RViz trước khi gửi goal.')
            return {'ok': True, 'message': self.message}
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
        # The HTTP switch may still be finishing. Avoid spawning a replacement on shutdown.
        if self.lock.acquire(timeout=30):
            try:
                self._stop_owned()
            except Exception as e:
                self.node.get_logger().error(str(e))
            finally:
                self.lock.release()
        else:
            self.node.get_logger().error('Manager còn bận khi dừng Dashboard; kiểm tra launch cũ.')
