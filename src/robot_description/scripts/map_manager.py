"""SLAM Toolbox map storage; service callbacks run on Dashboard ROS executor."""
import os
import re
import threading
from pathlib import Path as FsPath
from slam_toolbox.srv import SerializePoseGraph
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterType


class MapManager:
    def __init__(self, node, operation_lock):
        self.maps_dir = FsPath(os.environ.get('AGV_MAPS_DIR', str(FsPath.home() / 'xetuhanh' / 'maps'))).expanduser().resolve()
        self.map_save_lock = operation_lock
        self.pending_map_save = None
        self.pending_map_path = None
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
    def _wait_ros_future(future, timeout):
        # Called by HTTP threads. The existing rclpy.spin processes responses.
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
            return {'ok': True, 'message': f'Đã lưu {name} (.posegraph + .data).', 'path': str(prefix)}
        finally:
            self.map_save_lock.release()

