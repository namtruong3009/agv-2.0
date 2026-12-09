"""Đề xuất vị trí bằng AMCL theo yêu cầu khi xe đứng yên trên Dashboard Gazebo.
Không phát lệnh chuyển động hoặc TF. Không chấp nhận vị trí nếu chưa có xác nhận của người vận hành.
"""
import base64
import math
import os
import secrets
import signal
import subprocess
import threading
import time
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from std_srvs.srv import Empty
import yaml


def export_grid(prefix, grid):
    """Xuất lưới ảnh đúng hệ tọa độ bản đồ, không dùng ảnh chụp màn hình. Không ghi đè."""
    if grid is None:
        raise RuntimeError('Chưa có /map để xuất ảnh AMCL.')
    if abs(grid['yaw']) > 1e-5:
        raise RuntimeError('AMCL helper chỉ hỗ trợ grid có origin yaw = 0.')
    prefix = Path(prefix)
    pgm, meta = prefix.with_suffix('.pgm'), prefix.with_suffix('.yaml')
    if any(p.exists() or p.is_symlink() for p in (pgm, meta)):
        raise RuntimeError('Ảnh/YAML AMCL đã tồn tại, không ghi đè.')
    w,h = grid['width'],grid['height']
    cells = base64.b64decode(grid['cells'], validate=True)
    if len(cells) != w*h or 0 not in cells or 100 not in cells:
        raise RuntimeError('Grid chưa có vùng trống/vật cản hợp lệ.')
    # Các hàng ảnh PGM bắt đầu từ trên xuống; các hàng OccupancyGrid bắt đầu từ dưới lên.
    lut = bytes(254 if v <= 20 else 0 if 65 <= v <= 100 else 205 for v in range(256))
    rows = b''.join(cells[i*w:(i+1)*w].translate(lut) for i in range(h-1,-1,-1))
    created = []
    try:
        with pgm.open('xb') as f:
            created.append(pgm)
            f.write(f'P5\n{w} {h}\n255\n'.encode('ascii') + rows)
        with meta.open('x', encoding='utf-8') as f:
            created.append(meta)
            yaml.safe_dump(dict(image=pgm.name, mode='trinary', resolution=grid['resolution'],
                origin=[grid['x'],grid['y'],0.0], negate=0, occupied_thresh=0.65, free_thresh=0.196), f, sort_keys=False)
    except Exception:
        for p in created:
            p.unlink(missing_ok=True)
        raise


def yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def close_pose(a,b,dist,angle):
    return math.hypot(a[0]-b[0],a[1]-b[1]) <= dist and abs(math.atan2(math.sin(a[2]-b[2]),math.cos(a[2]-b[2]))) <= angle


class AMCLHelper:
    def __init__(self,node):
        self.node=node
        self.candidate=None
        self.closing=threading.Event()
        self.done=threading.Event(); self.done.set()
        self.log_path=Path.home()/'.ros'/'agv_amcl_helper.log'

    def _call(self,client,request,timeout=5):
        if self.closing.is_set():
            raise RuntimeError('Dashboard đang đóng.')
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('Không thấy service '+client.srv_name)
        future=client.call_async(request)
        try:
            return self.node.map_manager._wait_ros_future(future,timeout)
        finally:
            if not future.done(): future.cancel()

    def _context(self):
        manager=self.node.control_manager
        if not manager.enabled or not manager._alive() or manager.closing.is_set() or self.closing.is_set():
            raise RuntimeError('Chỉ dùng AMCL trong Gazebo do Dashboard quản lý.')
        manager._assert_stationary()
        mode, path=self.node.map_manager.slam_map_status()
        if mode!='localization' or not path or not manager._is_active('slam_toolbox'):
            raise RuntimeError('Nạp map và chuyển Localization trước.')
        prefix=self.node.map_manager.resolve_saved_map(Path(path).name)
        if str(prefix)!=path:
            raise RuntimeError('Map đang nạp không nằm trong thư mục maps quản lý.')
        with self.node.live_lock:
            scan=self.node.live_scan_msg
            grid=self.node.live_map
        if scan is None or time.monotonic()-scan[0]>0.7 or grid is None:
            raise RuntimeError('Chưa có bản đồ hoặc LiDAR mới.')
        return manager.proc,prefix,grid

    def _odom_pose(self):
        t=self.node.tf_buffer.lookup_transform('odom','base_footprint',Time())
        return (t.transform.translation.x,t.transform.translation.y,yaw_of(t.transform.rotation))

    def save_reference(self):
        """Chỉ dùng cho bản đồ cũ khi người vận hành đã xác nhận vị trí hiện tại là đúng."""
        if not self.node.operation_lock.acquire(blocking=False):
            raise RuntimeError('Đang có thao tác khác.')
        try:
            _,prefix,grid=self._context()
            export_grid(prefix,grid)
            return dict(ok=True,message='Đã xuất .pgm/.yaml cho '+prefix.name+'. Chỉ dùng nếu map đã được kiểm tra đúng.')
        finally:
            self.node.operation_lock.release()

    @staticmethod
    def _stop(proc):
        if proc is None or proc.poll() is not None: return
        for sig,seconds in ((signal.SIGINT,3),(signal.SIGTERM,2),(signal.SIGKILL,2)):
            try: os.killpg(proc.pid,sig)
            except ProcessLookupError: return
            try: proc.wait(timeout=seconds); return
            except subprocess.TimeoutExpired: pass
        raise RuntimeError('AMCL helper chưa thoát, kiểm tra tiến trình.')

    def search(self):
        if not self.node.operation_lock.acquire(blocking=False):
            raise RuntimeError('Đang có thao tác khác. Dừng WASD/goal trước.')
        self.done.clear(); self.candidate=None
        procs=[]; clients=[]; subs=[]
        try:
            owner,prefix,grid=self._context()
            odom=self._odom_pose()
            meta=prefix.with_suffix('.yaml'); pgm=prefix.with_suffix('.pgm')
            if not meta.is_file() or not pgm.is_file() or meta.is_symlink() or pgm.is_symlink():
                raise RuntimeError('Map chưa có .pgm/.yaml. Khi định vị đang đúng, bấm Tạo ảnh AMCL; không tạo ảnh từ map đang định vị sai.')
            if meta.stat().st_size > 65536 or pgm.stat().st_size > 20000000:
                raise RuntimeError('File bản đồ AMCL quá lớn.')
            with meta.open(encoding='utf-8') as f: cfg=yaml.safe_load(f)
            if not isinstance(cfg,dict) or Path(cfg.get('image','')).name!=pgm.name or (meta.parent/str(cfg.get('image',''))).resolve()!=pgm.resolve():
                raise RuntimeError('YAML phải trỏ đúng ảnh PGM cùng tên.')
            origin=cfg.get('origin',[])
            if len(origin)!=3 or abs(float(origin[2]))>1e-5:
                raise RuntimeError('AMCL helper cần bản đồ không xoay origin.')
            # Dùng không gian tên riêng để tránh xung đột /map, /initialpose, /amcl_pose và các service.
            ns='/agv_reloc_'+secrets.token_hex(4)
            qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            received=[]; poses=[]; data_lock=threading.Lock()
            def map_cb(msg):
                with data_lock: received[:]=[msg]
            def pose_cb(msg):
                with data_lock:
                    poses.append((time.monotonic(),msg)); del poses[:-30]
            subs.append(self.node.create_subscription(OccupancyGrid,ns+'/map',map_cb,qos))
            subs.append(self.node.create_subscription(PoseWithCovarianceStamped,ns+'/amcl_pose',pose_cb,qos))
            def client(typ,name):
                c=self.node.create_client(typ,ns+'/'+name); clients.append(c); return c
            def transition(name,ident):
                c=client(ChangeState,name+'/change_state'); req=ChangeState.Request(); req.transition.id=ident
                if not self._call(c,req,8).success: raise RuntimeError(name+' không chuyển được lifecycle.')
            def check():
                if any(p.poll() is not None for p in procs): raise RuntimeError('AMCL/Map Server thoát sớm. Xem '+str(self.log_path))
                if self.closing.is_set() or self.node.control_manager.closing.is_set(): raise RuntimeError('Dashboard đang đóng.')
                self.node.control_manager._assert_stationary()
                if not close_pose(odom,self._odom_pose(),0.04,0.08): raise RuntimeError('Xe đã đổi vị trí trong lúc AMCL tìm kiếm.')
            self.log_path.parent.mkdir(parents=True,exist_ok=True)
            with self.log_path.open('a',encoding='utf-8') as log:
                log.write('\n--- '+time.strftime('%Y-%m-%d %H:%M:%S')+' '+prefix.name+' '+ns+' ---\n'); log.flush()
                def spawn(pkg,exe,params):
                    executable=str(Path(get_package_prefix(pkg))/'lib'/pkg/exe)
                    args=[executable,'--ros-args','-r','__ns:='+ns]
                    for k,v in params.items(): args+=['-p',k+':='+str(v)]
                    p=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
                    procs.append(p)
                spawn('nav2_map_server','map_server',dict(use_sim_time='true',yaml_filename=str(meta),topic_name='map',frame_id='map',bond_heartbeat_period='0.0'))
                transition('map_server',Transition.TRANSITION_CONFIGURE); transition('map_server',Transition.TRANSITION_ACTIVATE)
                deadline=time.monotonic()+8
                while not received and time.monotonic()<deadline: check(); time.sleep(.1)
                if not received: raise RuntimeError('Map Server chưa phát bản đồ.')
                m=received[0]
                if m.header.frame_id!='map' or len(m.data)!=m.info.width*m.info.height or not (0<len(m.data)<=4000000) or abs(yaw_of(m.info.origin.orientation))>1e-5:
                    raise RuntimeError('Map AMCL không hợp lệ.')
                # Hình học bản đồ đã lưu phải khớp bản đồ SLAM đang nạp; từ chối các tệp không khớp.
                if (abs(m.info.resolution-grid['resolution'])>1e-5 or abs(m.info.origin.position.x-grid['x'])>0.075 or abs(m.info.origin.position.y-grid['y'])>0.075 or abs(m.info.width-grid['width'])>2 or abs(m.info.height-grid['height'])>2):
                    raise RuntimeError('Ảnh AMCL và map SLAM khác kích thước/gốc tọa độ. Kiểm tra cặp file.')
                if 0 not in m.data or 100 not in m.data or not any(m.data[y*m.info.width+x]==0 for y in range(0,m.info.height,2) for x in range(0,m.info.width,2)):
                    raise RuntimeError('Map thiếu ô trống hợp lệ hoặc vật cản.')
                offset=log.tell()
                spawn('nav2_amcl','amcl',dict(use_sim_time='true',tf_broadcast='false',base_frame_id='base_footprint',odom_frame_id='odom',global_frame_id='map',map_topic='map',scan_topic='/scan',first_map_only='true',set_initial_pose='false',min_particles=2000,max_particles=8000,max_beams=90,save_pose_rate='0.5',bond_heartbeat_period='0.0',resample_interval=1))
                transition('amcl',Transition.TRANSITION_CONFIGURE)
                # Service định vị toàn cục của Jazzy giả định map_ đã tồn tại. Chờ log nhận bản đồ rồi kích hoạt.
                deadline=time.monotonic()+10
                while time.monotonic()<deadline:
                    check()
                    with self.log_path.open('r',encoding='utf-8',errors='replace') as reader:
                        reader.seek(offset); ready=' map @ ' in reader.read()
                    if ready: break
                    time.sleep(.15)
                else: raise RuntimeError('AMCL chưa nhận map. Xem log.')
                transition('amcl',Transition.TRANSITION_ACTIVATE)
                global_client=client(Empty,'reinitialize_global_localization')
                update=client(Empty,'request_nomotion_update')
                self._call(global_client,Empty.Request())
                # Cho phép cập nhật thêm các lượt quét độc lập mà không nới lỏng điều kiện chấp nhận vị trí.
                started=time.monotonic(); stable=[]; seen=set()
                deadline=started+60.0
                attempts=0; counts=dict(samples=0,covariance=0,invalid=0,occupied=0,jump=0)
                def diagnostic(message):
                    log.write('[AGV AMCL] '+message+'\n'); log.flush()
                diagnostic('Search started: 60 s wall-clock budget, max 95 no-motion requests; covariance limits unchanged.')
                while time.monotonic()<deadline and attempts<95:
                    check(); attempts+=1
                    self._call(update,Empty.Request()); time.sleep(.65)
                    check()
                    with data_lock: samples=list(poses)
                    for arrived,p in samples:
                        stamp=(p.header.stamp.sec,p.header.stamp.nanosec)
                        if arrived<started or stamp in seen or stamp==(0,0) or p.header.frame_id!='map': continue
                        seen.add(stamp); counts['samples']+=1
                        q=p.pose.pose.orientation; pos=p.pose.pose.position
                        xyz=(pos.x,pos.y,yaw_of(q)); cov=[p.pose.covariance[k] for k in (0,7,35)]
                        detail=f"stamp={stamp[0]}.{stamp[1]:09d} x={xyz[0]:.3f} y={xyz[1]:.3f} yaw={xyz[2]:.3f} cov=({cov[0]:.4f}, {cov[1]:.4f}, {cov[2]:.4f})"
                        if not all(math.isfinite(v) for v in xyz+tuple(cov)) or any(v<0 for v in cov):
                            counts['invalid']+=1; stable=[]; diagnostic(detail+' rejected: invalid pose/covariance'); continue
                        if cov[0]>.09 or cov[1]>.09 or cov[2]>.12:
                            counts['covariance']+=1; stable=[]; diagnostic(detail+' rejected: covariance too high'); continue
                        ix=math.floor((xyz[0]-m.info.origin.position.x)/m.info.resolution); iy=math.floor((xyz[1]-m.info.origin.position.y)/m.info.resolution)
                        if not (0<=ix<m.info.width and 0<=iy<m.info.height) or m.data[iy*m.info.width+ix]!=0:
                            counts['occupied']+=1; stable=[]; diagnostic(detail+' rejected: outside/free-cell check'); continue
                        if stable and not close_pose(stable[-1][0],xyz,.10,.15):
                            counts['jump']+=1; stable=[]; diagnostic(detail+' reset: pose changed')
                        stable.append((xyz,cov))
                        diagnostic(detail+f' stable={len(stable)}/3')
                    if len(stable)>=3: break
                diagnostic(f"Search finished: requests={attempts}, elapsed={time.monotonic()-started:.1f}s, {counts}, stable={len(stable)}/3")
                if len(stable)<3:
                    if not counts['samples']:
                        raise RuntimeError('AMCL không nhận được mẫu /amcl_pose mới. Kiểm tra scan, TF, clock và QoS; xem log AMCL.')
                    raise RuntimeError(f"AMCL chưa hội tụ: {counts['samples']} mẫu, covariance cao {counts['covariance']}, ô không hợp lệ {counts['occupied']}, đổi pose {counts['jump']}. Không đặt lại vị trí; xem log AMCL.")
                check(); xyz,cov=stable[-1]
                token=secrets.token_hex(16)
                self.candidate=dict(token=token,owner=owner,prefix=str(prefix),pose=xyz,odom=odom,expires=time.monotonic()+60,cov=cov)
                return dict(ok=True,token=token,x=xyz[0],y=xyz[1],yaw=xyz[2],cov=cov,message='AMCL có vị trí đề xuất, chưa áp dụng. Kiểm tra vị trí và hướng thực tế trước khi xác nhận.')
        finally:
            try:
                for p in reversed(procs):
                    try: self._stop(p)
                    except Exception as exc: self.node.get_logger().error(str(exc))
                for s in subs: self.node.destroy_subscription(s)
                for c in clients: self.node.destroy_client(c)
            finally:
                self.node.operation_lock.release(); self.done.set()

    def apply(self,body):
        if not self.node.operation_lock.acquire(blocking=False): raise RuntimeError('Đang có thao tác khác.')
        try:
            c=self.candidate; self.candidate=None
            if not c or body.get('token')!=c['token'] or body.get('confirmed') is not True or time.monotonic()>c['expires']:
                raise RuntimeError('Đề xuất đã hết hạn hoặc chưa xác nhận. Tìm lại vị trí.')
            owner,prefix,grid=self._context()
            if owner is not c['owner'] or str(prefix)!=c['prefix'] or not close_pose(c['odom'],self._odom_pose(),.04,.08):
                raise RuntimeError('Map/phiên hoặc vị trí xe đã thay đổi. Tìm lại vị trí.')
            manager=self.node.control_manager
            if manager.initialpose_pub.get_subscription_count()==0: raise RuntimeError('Không có subscriber /initialpose.')
            # Dùng thời gian của lượt quét hiện tại (đồng hồ mô phỏng), không dùng đồng hồ thực.
            with self.node.live_lock: stamp=self.node.live_scan_msg[1].header.stamp
            x,y,yaw=c['pose']; msg=PoseWithCovarianceStamped(); msg.header.frame_id='map'; msg.header.stamp=stamp
            msg.pose.pose.position.x=x; msg.pose.pose.position.y=y
            msg.pose.pose.orientation.z=math.sin(yaw/2); msg.pose.pose.orientation.w=math.cos(yaw/2)
            msg.pose.covariance[0]=max(.04,c['cov'][0]); msg.pose.covariance[7]=max(.04,c['cov'][1]); msg.pose.covariance[35]=max(.04,c['cov'][2])
            manager.initialpose_pub.publish(msg); manager.pose_sent_at=time.monotonic()
            return dict(ok=True,message='Đã gửi Initial Pose cho SLAM Toolbox. Kiểm tra LiDAR khớp bản đồ trước khi gửi Goal.')
        finally: self.node.operation_lock.release()

    def close(self):
        self.closing.set(); self.done.wait(35)
