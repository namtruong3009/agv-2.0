"""Quản lý lưu bản đồ SLAM Toolbox; các hàm gọi lại của service chạy trên bộ thực thi ROS của Dashboard."""
import os
import base64
import math
import time
from rclpy.time import Time
import re
import threading
from pathlib import Path as FsPath
from slam_toolbox.srv import SerializePoseGraph
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterType
from amcl_helper import export_grid


class MapManager:
    def __init__(self, node, operation_lock):
        self.maps_dir = FsPath(os.environ.get('AGV_MAPS_DIR', str(FsPath.home() / 'xetuhanh' / 'maps'))).expanduser().resolve()
        self.map_save_lock = operation_lock
        self.pending_map_save = None
        self.pending_map_path = None
        self.node = node
        # Chỉ tin cậy vị trí gắn với bản đồ được lưu trong cùng tiến trình Mapping đang chạy.
        self.saved_poses = {}
        self.serialize_map_client = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        self.slam_parameters_client = node.create_client(GetParameters, '/slam_toolbox/get_parameters')

    def resolve_saved_map(self, name):
        if not isinstance(name, str) or re.fullmatch(r'[A-Za-z0-9_-]{1,64}', name) is None:
            raise ValueError('Tên map không hợp lệ.')
        prefix = self.maps_dir / name
        if self.pending_map_save is not None and not self.pending_map_save.done():
            raise RuntimeError('SLAM vẫn đang lưu map. Chưa được chuyển chế độ.')
        for suffix in ('.posegraph', '.data'):
            p = prefix.with_suffix(suffix)
            if p.is_symlink() or not p.is_file() or p.stat().st_size == 0:
                raise ValueError('Map chưa có đủ file .posegraph và .data hợp lệ.')
        return prefix

    @staticmethod
    def _pose_close(a, b):
        # Ngưỡng dung sai thận trọng khi chuyển chế độ lúc xe đứng yên, không phải độ chính xác định vị.
        return (math.hypot(a[0] - b[0], a[1] - b[1]) <= 0.10 and
                abs(math.atan2(math.sin(a[2] - b[2]), math.cos(a[2] - b[2]))) <= 0.15)

    def _capture_mapping_pose(self):
        """Đọc TF mới trong hệ tọa độ map. Không dùng tọa độ /odom hoặc dấu thời gian ROS theo đồng hồ thực."""
        manager = self.node.control_manager
        manager._assert_stationary()
        if not manager._alive() or not manager._is_active('slam_toolbox'):
            raise RuntimeError('SLAM Mapping chưa active hoặc không do Dashboard quản lý.')
        if self.slam_map_status()[0] != 'mapping':
            raise RuntimeError('Không còn ở Mapping.')
        with self.node.live_lock:
            scan = self.node.live_scan_msg
            have_map = self.node.live_map is not None
        if not have_map or scan is None or time.monotonic() - scan[0] >= 0.7:
            raise RuntimeError('Chưa có map hoặc LiDAR mới.')
        t = self.node.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
        scan_stamp = scan[1].header.stamp.sec + scan[1].header.stamp.nanosec * 1e-9
        if stamp <= 0 or scan_stamp <= 0 or abs(stamp - scan_stamp) > 1.0:
            raise RuntimeError('TF map -> base_footprint chưa mới so với LiDAR.')
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w*q.z + q.x*q.y), 1.0 - 2.0 * (q.y*q.y + q.z*q.z))
        pose = (float(t.transform.translation.x), float(t.transform.translation.y), float(yaw))
        if not all(math.isfinite(v) for v in pose):
            raise RuntimeError('TF không hợp lệ.')
        return pose

    def _capture_pose_retry(self):
        last_error = None
        for attempt in range(3):
            try:
                return self._capture_mapping_pose()
            except Exception as exc:
                last_error = exc
                if attempt < 2:
                    time.sleep(0.25)
        raise last_error

    @staticmethod
    def _free_on_saved_grid(grid, pose):
        if grid is None:
            return False
        dx, dy = pose[0] - grid['x'], pose[1] - grid['y']
        c, sn = math.cos(grid['yaw']), math.sin(grid['yaw'])
        ix = math.floor((c * dx + sn * dy) / grid['resolution'])
        iy = math.floor((-sn * dx + c * dy) / grid['resolution'])
        w, h = grid['width'], grid['height']
        if not (0 <= ix < w and 0 <= iy < h):
            return False
        cells = base64.b64decode(grid['cells'], validate=True)
        # OccupancyGrid: 255 biểu diễn ô chưa biết (-1), 0 biểu diễn ô trống.
        return len(cells) == w * h and cells[iy * w + ix] == 0

    def initial_pose_for(self, prefix):
        """Đọc TF hiện tại trước khi dừng tiến trình Mapping; không sử dụng lại vị trí đã cũ."""
        record = self.saved_poses.get(str(prefix))
        manager = self.node.control_manager
        if record is None or record['owner'] is not manager.proc or not manager._alive():
            return None, 'Không có pose cùng phiên Mapping cho map này; kiểm tra và đặt Initial Pose nếu cần.'
        if self.slam_map_status()[0] != 'mapping':
            return None, 'Không ở phiên Mapping đã lưu map; kiểm tra định vị thủ công.'
        if record['pose'] is None:
            raise RuntimeError('Auto Initial Pose: không xác nhận được pose khi lưu map. Giữ Mapping, dừng xe rồi lưu map bằng tên mới. ' + record['note'])
        try:
            current = self._capture_pose_retry()
        except Exception as exc:
            raise RuntimeError('Auto Initial Pose: chưa lấy được vị trí mới. Giữ Mapping, dừng xe và thử lại. ' + str(exc)) from exc
        # Cùng phiên đồ thị tư thế không đủ để khẳng định bản đồ cũ vẫn
        # khớp hình học sau khi hiệu chỉnh khép vòng. Nếu xe đã di chuyển, chỉ
        # chấp nhận ảnh lưới không thay đổi và vị trí thuộc ô trống đã biết.
        if not self._pose_close(record['pose'], current):
            with self.node.live_lock:
                grid = self.node.live_map
            saved_grid = record['grid']
            if saved_grid is None or grid is None or grid['rev'] != saved_grid['rev']:
                raise RuntimeError('Auto Initial Pose: xe đã di chuyển và bản đồ Mapping đã thay đổi hoặc chưa có snapshot ổn định. Dừng xe, lưu map mới rồi nạp lại.')
            if not self._free_on_saved_grid(saved_grid, current):
                raise RuntimeError('Auto Initial Pose: vị trí mới không nằm trong ô trống của bản đồ đã lưu. Giữ Mapping và kiểm tra vị trí.')
        elif record['grid'] is not None and not self._free_on_saved_grid(record['grid'], current):
            raise RuntimeError('Auto Initial Pose: vị trí hiện tại không nằm trong ô trống của bản đồ đã lưu. Giữ Mapping và kiểm tra vị trí.')
        self.node.get_logger().info('Auto Initial Pose (TF before switch): X=%.3f Y=%.3f Yaw=%.3f rad' % current)
        return current, ''

    def verify_start_pose(self, pose):
        req = GetParameters.Request()
        req.names = ['map_start_pose']
        future = self.slam_parameters_client.call_async(req)
        try:
            values = self._wait_ros_future(future, 3.0).values
            if len(values) != 1 or values[0].type != ParameterType.PARAMETER_DOUBLE_ARRAY:
                raise RuntimeError('SLAM chưa nhận map_start_pose dạng mảng số thực.')
            actual = values[0].double_array_value
            if len(actual) != 3 or any(abs(a-b) > 1e-6 for a,b in zip(actual,pose)):
                raise RuntimeError('map_start_pose thực tế không khớp Auto Initial Pose.')
        finally:
            if not future.done():
                future.cancel()

    @staticmethod
    def _wait_ros_future(future, timeout):
        # Được gọi từ các luồng HTTP. rclpy.spin hiện tại xử lý các phản hồi.
        ready = threading.Event()
        future.add_done_callback(lambda _: ready.set())
        if not future.done() and not ready.wait(timeout):
            raise TimeoutError('ROS2 chưa phản hồi trong thời gian chờ.')
        return future.result()

    def slam_map_status(self):
        if not self.slam_parameters_client.wait_for_service(timeout_sec=1.0):
            return '', ''
        req = GetParameters.Request()
        req.names = ['mode', 'map_file_name']
        future = self.slam_parameters_client.call_async(req)
        try:
            response = self._wait_ros_future(future, 3.0)
        except Exception:
            if not future.done():
                future.cancel()
            return '', ''
        values = [v.string_value if v.type == ParameterType.PARAMETER_STRING else '' for v in response.values]
        return tuple((values + ['', ''])[:2])

    def list_saved_maps(self):
        mode, active_map = self.slam_map_status()
        maps = []
        if self.maps_dir.is_dir():
            for graph in sorted(self.maps_dir.glob('*.posegraph')):
                data = graph.with_suffix('.data')
                prefix = graph.with_suffix('')
                if prefix == self.pending_map_path and self.pending_map_save is not None and not self.pending_map_save.done():
                    continue
                if graph.is_symlink() or data.is_symlink():
                    continue
                if graph.is_file() and data.is_file() and graph.stat().st_size > 0 and data.stat().st_size > 0:
                    maps.append({'name': prefix.name, 'path': str(prefix)})
        return {'ok': True, 'directory': str(self.maps_dir), 'mode': mode, 'active_map': active_map, 'maps': maps}

    def save_pose_graph(self, name):
        if not isinstance(name, str) or re.fullmatch(r'[A-Za-z0-9_-]{1,64}', name) is None:
            raise ValueError('Tên map không hợp lệ.')
        if not self.map_save_lock.acquire(blocking=False):
            raise RuntimeError('Đang có yêu cầu lưu map khác.')
        try:
            if self.pending_map_save is not None and not self.pending_map_save.done():
                raise RuntimeError('Yêu cầu lưu trước vẫn đang xử lý. Không gửi lại.')
            mode, _ = self.slam_map_status()
            if mode != 'mapping':
                raise RuntimeError('Chỉ lưu được Pose Graph khi SLAM đang ở chế độ Mapping.')
            self.maps_dir.mkdir(parents=True, exist_ok=True)
            prefix = self.maps_dir / name
            graph = prefix.with_suffix('.posegraph')
            data = prefix.with_suffix('.data')
            if any(p.exists() or p.is_symlink() for p in (graph, data)):
                raise ValueError('Tên map đã tồn tại. Hãy chọn tên khác.')
            if not self.serialize_map_client.wait_for_service(timeout_sec=2.0):
                raise RuntimeError('Không tìm thấy service /slam_toolbox/serialize_map.')
            # Ghi nhận vị trí trước và sau khi tuần tự hóa để tránh gán vị trí đang di chuyển cho bản đồ đã lưu.
            manager = self.node.control_manager
            owner = manager.proc
            pose_before = None
            pose_note = ''
            try:
                pose_before = self._capture_pose_retry()
            except Exception as exc:
                pose_note = str(exc)
            with self.node.live_lock:
                amcl_grid_before = self.node.live_map
            req = SerializePoseGraph.Request()
            req.filename = str(prefix)
            future = self.serialize_map_client.call_async(req)
            self.pending_map_path = prefix
            self.pending_map_save = future
            try:
                response = self._wait_ros_future(future, 30.0)
            except TimeoutError:
                raise TimeoutError('Chưa nhận phản hồi lưu map. Có thể SLAM vẫn đang ghi file; kiểm tra lại danh sách trước khi thử lại.')
            if response.result != SerializePoseGraph.Response.RESULT_SUCCESS:
                raise RuntimeError(f'SLAM báo lỗi lưu map (result={response.result}).')
            if not all(p.is_file() and not p.is_symlink() and p.stat().st_size > 0 for p in (graph, data)):
                raise RuntimeError('Chưa thấy đủ hai file .posegraph và .data hợp lệ.')
            pose = None
            if pose_before is not None:
                try:
                    after = self._capture_pose_retry()
                    if owner is manager.proc and self._pose_close(pose_before, after):
                        pose = after
                    else:
                        pose_note = 'Vị trí thay đổi trong lúc lưu map.'
                except Exception as exc:
                    pose_note = str(exc)
            with self.node.live_lock:
                amcl_grid_after = self.node.live_map
            saved_grid = None
            if (pose is not None and amcl_grid_before is not None and
                    amcl_grid_after is not None and amcl_grid_before['rev'] == amcl_grid_after['rev']):
                saved_grid = amcl_grid_after
            # Lưu cả trường hợp lấy vị trí thất bại. Bản đồ vừa lưu không được âm thầm
            # quay về vị trí cấu hình (0,0,0) trong cùng phiên Mapping.
            if owner is manager.proc and manager._alive():
                self.saved_poses = {k:v for k,v in self.saved_poses.items() if v['owner'] is owner}
                self.saved_poses[str(prefix)] = dict(owner=owner, pose=pose, grid=saved_grid, note=pose_note)
            message = f'Đã lưu {name} (.posegraph + .data).'
            if pose is not None:
                message += f' Auto Initial Pose: X={pose[0]:.3f}, Y={pose[1]:.3f}, Yaw={math.degrees(pose[2]):.1f}°.'
            else:
                message += ' Chưa lưu được Auto Initial Pose: ' + pose_note + ' Dừng xe và lưu map bằng tên mới trước khi dùng Auto Initial Pose.'
            # Xuất ảnh lưới tĩnh tùy chọn cho AMCL theo yêu cầu. Vẫn coi việc lưu Pose Graph
            # là thành công ngay cả khi lưới chưa đủ ổn định để xuất ảnh.
            try:
                with self.node.live_lock:
                    amcl_grid_after = self.node.live_map
                if pose is None or amcl_grid_before is None or amcl_grid_after is None or amcl_grid_before['rev'] != amcl_grid_after['rev']:
                    raise RuntimeError('Vị trí hoặc OccupancyGrid chưa ổn định trong lúc lưu.')
                export_grid(prefix, amcl_grid_after)
                message += ' Đã xuất thêm .pgm/.yaml cho AMCL.'
            except Exception as exc:
                message += ' Chưa xuất ảnh AMCL: ' + str(exc) + ' Có thể tạo ảnh sau khi đã nạp map và xác nhận định vị đúng.'
            return {'ok': True, 'message': message, 'path': str(prefix), 'initial_pose': pose}
        finally:
            self.map_save_lock.release()

