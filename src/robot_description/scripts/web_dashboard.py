#!/usr/bin/env python3
import math
import json
import time
import threading
import os
import base64
from urllib.parse import urlsplit, parse_qs
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import Buffer, TransformListener
from map_manager import MapManager
from agv_control_manager import AGVControlManager
from amcl_helper import AMCLHelper

TYPE_MAP = {
    'nav_msgs/msg/Odometry': Odometry,
    'geometry_msgs/msg/Twist': Twist,
    'sensor_msgs/msg/Imu': Imu,
    'geometry_msgs/msg/PoseStamped': PoseStamped,
    'geometry_msgs/msg/PoseWithCovarianceStamped': PoseWithCovarianceStamped,
}

HTML_PAGE = """<!DOCTYPE html>
<html lang="vi">
<head>
  <meta charset="UTF-8">
  <title>ROS 2 Control, EKF & SLAM Dashboard</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body { background: #11111b; color: #cdd6f4; font-family: 'Segoe UI', sans-serif; padding: 12px; }
    .header { display: flex; justify-content: space-between; align-items: center; background: #1e1e2e; padding: 10px 16px; border-radius: 10px; margin-bottom: 10px; border: 1px solid #313244; }
    .header h2 { color: #89b4fa; font-size: 17px; }

    .conn-badge { padding: 6px 12px; border-radius: 6px; font-weight: bold; font-size: 13px; display: inline-block; }
    .conn-ok { background: rgba(166, 227, 161, 0.15); color: #a6e3a1; border: 1px solid #a6e3a1; }
    .conn-lost { background: rgba(243, 139, 168, 0.2); color: #f38ba8; border: 1px solid #f38ba8; animation: blink 1s infinite; }
    @keyframes blink { 50% { opacity: 0.4; } }

    .alert-banner { display: none; background: #3b1c26; color: #f38ba8; border: 1px solid #f38ba8; padding: 10px 16px; border-radius: 8px; margin-bottom: 10px; font-weight: bold; font-size: 14px; }

    .tabs { display: flex; gap: 8px; margin-bottom: 10px; border-bottom: 2px solid #313244; padding-bottom: 8px; }
    .tab-btn { background: #1e1e2e; color: #a6adc8; border: 1px solid #45475a; padding: 8px 16px; border-radius: 8px; cursor: pointer; font-weight: bold; font-size: 13px; }
    .tab-btn.active { background: #89b4fa; color: #11111b; border-color: #89b4fa; }

    .control-bar { display: flex; flex-wrap: wrap; gap: 10px; align-items: center; background: #181825; padding: 10px 14px; border-radius: 8px; margin-bottom: 10px; border: 1px solid #45475a; font-size: 13px; }
    select, button { padding: 6px 10px; border-radius: 6px; border: 1px solid #45475a; background: #313244; color: #cdd6f4; font-size: 13px; }
    .btn { background: #a6e3a1; color: #11111b; border: none; font-weight: bold; cursor: pointer; }
    .btn-clear { background: #f38ba8; color: #11111b; border: none; font-weight: bold; cursor: pointer; }

    .manual-pad { display:grid; grid-template-columns:repeat(3,64px); gap:6px; align-items:center; flex-shrink:0; }
    .manual-pad button { min-height:50px; font-weight:bold; font-size:15px; touch-action:none; user-select:none; cursor:pointer; }
    .manual-pad button small { display:block; font-size:10px; font-weight:normal; }
    .manual-pad button:disabled { opacity:.45; cursor:not-allowed; }
    .manual-pad button.manual-pressed { background:#89b4fa; color:#11111b; border-color:#89b4fa; }
    .manual-pad .manual-space { grid-column:1 / -1; min-height:32px; font-size:12px; background:#f38ba8; color:#11111b; }
    .manual-details { display:flex; flex-direction:column; gap:8px; flex:1; min-width:240px; }
    .manual-actions { display:flex; flex-wrap:wrap; gap:8px; align-items:center; }
    .kpi-row { display: grid; grid-template-columns: repeat(4, 1fr); gap: 10px; margin-bottom: 10px; }
    .kpi { background: #1e1e2e; padding: 9px 12px; border-radius: 8px; border-left: 4px solid #89b4fa; font-family: monospace; font-size: 12.5px; }
    .kpi-title { color: #a6adc8; font-size: 11px; margin-bottom: 3px; font-family: sans-serif; }

    .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; }
    .card { background: #1e1e2e; padding: 10px; border-radius: 10px; border: 1px solid #313244; height: 290px; display: flex; flex-direction: column; }
    .card-full { grid-column: span 2; height: 290px; }
    .card h3 { font-size: 13px; color: #f9e2af; margin-bottom: 4px; display: flex; justify-content: space-between; }
    .legend { display: flex; flex-wrap: wrap; gap: 12px; font-size: 12px; margin-bottom: 4px; }
    .legend span { display: inline-flex; align-items: center; gap: 5px; cursor: pointer; user-select: none; }
    .dot { width: 10px; height: 10px; border-radius: 2px; display: inline-block; }
    canvas { flex: 1; width: 100%; height: 100%; background: #181825; border-radius: 6px; border: 1px solid #313244; }
    .tab-panel { display: none; }
    .tab-panel.active { display: block; }
    .sub-tag { font-size: 11px; color: #a6adc8; font-weight: normal; font-family: monospace; }
  </style>
</head>
<body>

  <div class="header">
    <h2>ROS 2 REAL-TIME ALGORITHM MONITOR (PID & EKF & SLAM)</h2>
    <div style="display:flex; align-items:center; gap:10px;">
      <span id="connBadge" class="conn-badge conn-lost">● ĐANG KIỂM TRA MÔ HÌNH...</span>
      <button class="btn" onclick="refreshTopics()">↻ Quét Topic</button>
      <button class="btn" onclick="exportCSV()">⬇ Xuất CSV</button>
      <button class="btn-clear" onclick="clearAll()">✖ Xóa đồ thị</button>
    </div>
  </div>

  <div id="alertBanner" class="alert-banner">
    ⚠ KHÔNG NHẬN ĐƯỢC TÍN HIỆU TỪ MÔ HÌNH ROBOT! (Gazebo đã tắt, tạm dừng hoặc chưa chạy file launch). Đồ thị đang tự động tạm dừng để tránh vẽ dữ liệu ảo.
  </div>

  <div class="tabs">
    <button class="tab-btn active" onclick="switchTab('tab_pid', this)">1. Bộ điều khiển PID (Vận tốc & Heading)</button>
    <button class="tab-btn" onclick="switchTab('tab_ekf', this)">2. Bộ lọc EKF (5 Đồ thị So sánh)</button>
    <button class="tab-btn" onclick="switchTab('tab_slam', this)">3. SLAM & Quy hoạch A* (Quỹ đạo 2D)</button>
    <button class="tab-btn" onclick="switchTab('tab_custom', this)">4. Tự chọn Topic bất kỳ</button>
    <button class="tab-btn" onclick="switchTab('tab_maps', this); refreshMaps()">5. Quản lý bản đồ</button>
    <button class="tab-btn" onclick="switchTab('tab_live', this); refreshLive()">6. Bản đồ trực tiếp</button>
  </div>

  <!-- ================= TAB 1: BỘ ĐIỀU KHIỂN PID ================= -->
  <div id="tab_pid" class="tab-panel active">
    <div class="control-bar">
      <strong style="color:#f9e2af;">Cấu hình kênh đo PID:</strong>
      <label>Topic Đặt (Setpoint):</label>
      <select id="pidRefTopic" onchange="updatePidLabels()"></select>
      <label>Topic Phản hồi (Feedback):</label>
      <select id="pidFbTopic" onchange="updatePidLabels()"></select>
      <label>Nguồn Heading Đặt:</label>
      <select id="pidYawRefMode">
        <option value="integrated">Tích phân từ vận tốc góc đặt (∫w_ref dt)</option>
        <option value="goal_pose">Hướng theo đích /goal_pose</option>
        <option value="ref_topic">Lấy trường yaw của Topic Đặt</option>
      </select>
      <button class="btn" style="background:#89b4fa;" onclick="syncYawRef()">Đồng bộ Góc Đặt = Odom</button>
    </div>

    <div class="kpi-row">
      <div class="kpi" style="border-color:#f9e2af;">
        <div class="kpi-title">VẬN TỐC DÀI (ĐẶT vs ODOM)</div>
        <div id="kpi_pid_v">Ref: 0.00 | Fb: 0.00 m/s</div>
      </div>
      <div class="kpi" style="border-color:#a6e3a1;">
        <div class="kpi-title">HEADING / YAW (ĐẶT vs ODOM)</div>
        <div id="kpi_pid_yaw">Ref: 0.0° | Fb: 0.0°</div>
      </div>
      <div class="kpi" style="border-color:#89b4fa;">
        <div class="kpi-title">VẬN TỐC GÓC (ĐẶT vs ODOM)</div>
        <div id="kpi_pid_w">Ref: 0.00 | Fb: 0.00 rad/s</div>
      </div>
      <div class="kpi" style="border-color:#f38ba8;">
        <div class="kpi-title">SAI SỐ TỨC THỜI (|e_v| / |e_yaw|)</div>
        <div id="kpi_pid_err">e_v: 0.000 m/s | e_yaw: 0.0°</div>
      </div>
    </div>

    <div class="grid">
      <div class="card">
        <h3><span>1. Đáp ứng Vận tốc dài v (m/s): Đặt vs Thực tế</span></h3>
        <div class="legend" id="leg_pid_v"></div>
        <canvas id="c_pid_v"></canvas>
      </div>
      <div class="card">
        <h3><span>2. Đáp ứng Góc hướng Heading / Yaw (Độ): Đặt vs Thực tế</span></h3>
        <div class="legend" id="leg_pid_yaw"></div>
        <canvas id="c_pid_yaw"></canvas>
      </div>
      <div class="card">
        <h3><span>3. Đáp ứng Vận tốc góc ω (rad/s): Đặt vs Thực tế</span></h3>
        <div class="legend" id="leg_pid_w"></div>
        <canvas id="c_pid_w"></canvas>
      </div>
      <div class="card">
        <h3><span>4. Đồ thị Sai số bám PID theo thời gian (e_v & e_ω)</span></h3>
        <div class="legend" id="leg_pid_err"></div>
        <canvas id="c_pid_err"></canvas>
      </div>
    </div>
  </div>

  <!-- ================= TAB 2: ĐỊNH VỊ EKF (5 ĐỒ THỊ) ================= -->
  <div id="tab_ekf" class="tab-panel">
    <div class="control-bar">
      <strong style="color:#f9e2af;">Cấu hình các Topic đầu vào/đầu ra EKF:</strong>
      <label>Topic Odom:</label>
      <select id="ekfOdomTopic" onchange="updateEkfLabels()"></select>
      <label>Topic IMU:</label>
      <select id="ekfImuTopic" onchange="updateEkfLabels()"></select>
      <label>Topic EKF:</label>
      <select id="ekfFilteredTopic" onchange="updateEkfLabels()"></select>
    </div>

    <div class="kpi-row">
      <div class="kpi" style="border-color:#f38ba8;">
        <div class="kpi-title">VỊ TRÍ (X, Y) ODOM vs EKF</div>
        <div id="kpi_ekf_pos">Odom:(0.00, 0.00) | EKF:(0.00, 0.00)</div>
      </div>
      <div class="kpi" style="border-color:#89b4fa;">
        <div class="kpi-title">YAW (ODOM vs EKF) & Vy EKF</div>
        <div id="kpi_ekf_yaw">Yaw: 0.0° vs 0.0° | Vy: 0.00 m/s</div>
      </div>
      <div class="kpi" style="border-color:#cba6f7;">
        <div class="kpi-title">PHƯƠNG SAI EKF (pose.cov[0],[7],[35] | twist.cov[0])</div>
        <div id="kpi_ekf_cov">P_x:0.000 P_y:0.000 P_yaw:0.000 P_vx:0.000</div>
      </div>
      <div class="kpi" style="border-color:#a6e3a1;">
        <div class="kpi-title">TẦN SỐ DỮ LIỆU NHẬN (Hz)</div>
        <div id="kpi_ekf_hz">Odom: 0Hz | IMU: 0Hz | EKF: 0Hz</div>
      </div>
    </div>

    <div class="grid">
      <div class="card">
        <h3>
          <span>1. Vị trí X theo thời gian (m): X Odom vs X EKF</span>
          <span class="sub-tag">pose.pose.position.x</span>
        </h3>
        <div class="legend" id="leg_ekf_x"></div>
        <canvas id="c_ekf_x"></canvas>
      </div>

      <div class="card">
        <h3>
          <span>2. Vị trí Y theo thời gian (m): Y Odom vs Y EKF</span>
          <span class="sub-tag">pose.pose.position.y</span>
        </h3>
        <div class="legend" id="leg_ekf_y"></div>
        <canvas id="c_ekf_y"></canvas>
      </div>

      <div class="card">
        <h3>
          <span>3. Góc Heading / Yaw (Độ): Yaw Odom vs Yaw EKF</span>
          <span class="sub-tag">pose.pose.orientation</span>
        </h3>
        <div class="legend" id="leg_ekf_yaw"></div>
        <canvas id="c_ekf_yaw"></canvas>
      </div>

      <div class="card">
        <h3>
          <span>4. Vận tốc dài Vx (m/s): Vx Odom vs Vx EKF</span>
          <span class="sub-tag">twist.twist.linear.x</span>
        </h3>
        <div class="legend" id="leg_ekf_vx"></div>
        <canvas id="c_ekf_vx"></canvas>
      </div>

      <div class="card card-full">
        <h3>
          <span>5. Vận tốc góc ωz (rad/s): ωz IMU vs ωz EKF</span>
          <span class="sub-tag">angular_velocity.z vs twist.twist.angular.z</span>
        </h3>
        <div class="legend" id="leg_ekf_wz"></div>
        <canvas id="c_ekf_wz"></canvas>
      </div>
    </div>
  </div>

  <!-- ================= TAB 3: SLAM VÀ A* ================= -->
  <div id="tab_slam" class="tab-panel">
    <div class="control-bar">
      <strong style="color:#f9e2af;">Cấu hình Topic SLAM & Quy hoạch A*:</strong>
      <label>Topic Odom:</label>
      <select id="slamOdomTopic" onchange="updateSlamLabels()"></select>

      <label>Topic EKF:</label>
      <select id="slamEkfTopic" onchange="updateSlamLabels()"></select>

      <label>Topic Vị trí SLAM:</label>
      <select id="slamPoseTopic" onchange="updateSlamLabels()"></select>

      <label>Topic Đường A* (Path):</label>
      <select id="slamPathTopic" onchange="updateSlamLabels()"></select>
    </div>

    <div class="kpi-row">
      <div class="kpi" style="border-color:#a6e3a1;">
        <div class="kpi-title">TỌA ĐỘ SLAM HIỆN TẠI (X, Y, Yaw)</div>
        <div id="kpi_slam_pose">X: 0.00 | Y: 0.00 | Yaw: 0.0°</div>
      </div>
      <div class="kpi" style="border-color:#f9e2af;">
        <div class="kpi-title">THÔNG SỐ ĐƯỜNG QUY HOẠCH A*</div>
        <div id="kpi_slam_path">Số điểm: 0 | Chiều dài: 0.00 m</div>
      </div>
      <div class="kpi" style="border-color:#89b4fa;">
        <div class="kpi-title">KHOẢNG CÁCH TỚI ĐÍCH & SAI SỐ BÁM</div>
        <div id="kpi_slam_goal">Cách đích: 0.00 m | Lệch đường: 0.000 m</div>
      </div>
      <div class="kpi" style="border-color:#f38ba8;">
        <div class="kpi-title">ĐỘ LỆCH ĐỊNH VỊ (|SLAM - EKF| / |SLAM - Odom|)</div>
        <div id="kpi_slam_diff">0.000 m / 0.000 m</div>
      </div>
    </div>

    <div class="grid">
      <div class="card" style="height: 430px;">
        <h3>
          <span>1. Quỹ đạo 2D (X - Y) & Đường quy hoạch A*</span>
          <span class="sub-tag">Click tên chú thích để Ẩn/Hiện</span>
        </h3>
        <div class="legend" id="leg_traj"></div>
        <canvas id="c_traj"></canvas>
      </div>

      <div style="display:flex; flex-direction:column; gap:12px;">
        <div class="card" style="height: 209px;">
          <h3>
            <span>2. Sai số bám quỹ đạo A* (Cross-Track Error) & Khoảng cách đích (m)</span>
          </h3>
          <div class="legend" id="leg_slam_cte"></div>
          <canvas id="c_slam_cte"></canvas>
        </div>

        <div class="card" style="height: 209px;">
          <h3>
            <span>3. So sánh Góc hướng Yaw (Độ): SLAM vs EKF vs Odom</span>
          </h3>
          <div class="legend" id="leg_slam_yaw"></div>
          <canvas id="c_slam_yaw"></canvas>
        </div>
      </div>
    </div>
  </div>

  <!-- ================= TAB 4: ĐỒ THỊ TÙY CHỈNH ================= -->
  <div id="tab_custom" class="tab-panel">
    <div class="control-bar">
      <strong style="color:#f9e2af;">+ Ghép thêm đường vào đồ thị tùy chọn:</strong>
      <label>Topic:</label>
      <select id="customTopicSelect"></select>
      <label>Trường (Field):</label>
      <select id="customFieldSelect">
        <option value="v">linear.x / vận tốc dài Vx (m/s)</option>
        <option value="vy">linear.y / vận tốc ngang Vy (m/s)</option>
        <option value="w">angular.z / vận tốc góc ωz (rad/s)</option>
        <option value="yaw">orientation.yaw / heading (độ)</option>
        <option value="x">position.x (m)</option>
        <option value="y">position.y (m)</option>
      </select>
      <button class="btn" style="background:#89b4fa;" onclick="addCustomSeries()">+ Vẽ thêm</button>
      <button class="btn-clear" onclick="resetCustomSeries()">Xóa hết đường</button>
    </div>
    <div class="card" style="height: 460px;">
      <h3><span>Đồ thị So sánh Tùy chọn</span></h3>
      <div class="legend" id="leg_custom"></div>
      <canvas id="c_custom"></canvas>
    </div>
  </div>

  <!-- ================= TAB 5: QUẢN LÝ BẢN ĐỒ ================= -->
  <div id="tab_maps" class="tab-panel">
    <div class="control-bar">
      <strong style="color:#f9e2af;">SLAM Map Manager</strong>
      <span id="mapMode">Chưa kiểm tra SLAM</span>
      <button class="btn" onclick="refreshMaps()">↻ Làm mới</button>
    </div>
    <div class="grid">
      <div class="card" style="height:auto; min-height:190px; gap:12px;">
        <h3>Lưu Pose Graph</h3>
        <label for="mapName">Tên bản đồ mới (chữ không dấu, số, _ hoặc -)</label>
        <input id="mapName" maxlength="64" placeholder="map_demo" style="padding:8px; background:#313244; color:#cdd6f4; border:1px solid #45475a; border-radius:6px;">
        <button id="saveMapBtn" class="btn" onclick="saveMap()" disabled>Lưu bản đồ</button>
        <small>Chỉ lưu trong chế độ Mapping. Dừng robot trước khi lưu. Không ghi đè bản đồ đã tồn tại.</small>
        <div id="mapStatus" role="status" style="white-space:pre-wrap; overflow-wrap:anywhere; color:#f9e2af;"></div>
      </div>
      <div class="card" style="height:auto; min-height:190px; gap:12px;">
        <h3>Bản đồ đã lưu</h3>
        <div id="mapsDirectory" style="font-size:12px; overflow-wrap:anywhere;"></div>
        <select id="savedMaps" onchange="showSelectedMap()"></select>
        <div id="mapSelected" style="font-family:monospace; font-size:12px; overflow-wrap:anywhere;"></div>
        <button id="loadMapBtn" class="btn" onclick="switchAgvMode('localization')" disabled>Nạp map &amp; chuyển tự hành</button>
        <button id="newMapBtn" class="btn" style="background:#89b4fa;" onclick="switchAgvMode('mapping')" disabled>Quét bản đồ mới</button>
        <div id="managerStatus" style="font-size:12px; white-space:pre-wrap; overflow-wrap:anywhere;"></div>
        <small>Chỉ thử trong Gazebo. Hủy goal, dừng xe, nhả phím và đóng teleop trước khi chuyển. Kiểm tra vị trí trên RViz trước khi gửi goal mới.</small>
      </div>
    </div>
  </div>

  <div id="tab_live" class="tab-panel">
    <div class="control-bar">
      <strong style="color:#f9e2af;">Bản đồ SLAM trực tiếp</strong>
      <label><input type="checkbox" id="liveScan" checked onchange="drawLive()"> LiDAR</label>
      <label><input type="checkbox" id="livePath" checked onchange="drawLive()"> Path A*</label>
      <label><input type="checkbox" id="liveRobot" checked onchange="drawLive()"> AGV</label>
      <button onclick="liveZoom=Math.min(8,liveZoom*1.25);drawLive()">+</button>
      <button onclick="liveZoom=Math.max(1,liveZoom/1.25);drawLive()">−</button>
      <button onclick="liveZoom=1;drawLive()">Vừa khung</button>
      <label><input type="checkbox" id="liveFollow" onchange="drawLive()"> Theo xe</label>
      <span id="liveInfo" style="color:#a6adc8;">Chờ /map</span>
    </div>
    <div class="control-bar" style="align-items:center;">
      <div class="manual-pad" aria-label="Bảng điều khiển WASD">
        <span></span><button type="button" data-manual-key="w" disabled aria-label="Tiến">↑ W<small>Tiến</small></button><span></span>
        <button type="button" data-manual-key="a" disabled aria-label="Quay trái">← A<small>Trái</small></button>
        <button type="button" data-manual-key="s" disabled aria-label="Lùi">↓ S<small>Lùi</small></button>
        <button type="button" data-manual-key="d" disabled aria-label="Quay phải">→ D<small>Phải</small></button>
        <button type="button" class="manual-space" id="manualPadStop" onclick="stopManual()" disabled>■ SPACE – NGẮT</button>
      </div>
      <div class="manual-details">
        <strong style="color:#f9e2af;">Điều khiển tay · Mapping (Gazebo)</strong>
        <div class="manual-actions">
          <button class="btn" id="manualArm" onclick="armManual()">Bật WASD</button>
          <button class="btn-clear" id="manualStop" onclick="stopManual()" disabled>Ngắt điều khiển tay</button>
        </div>
        <span>Giữ nút chuột hoặc phím WASD để chạy; nhả ra để dừng. Space: ngắt phiên.</span>
        <span id="manualStatus" role="status">Chưa bật.</span>
        <small style="color:#f9e2af;">Chỉ mô phỏng Mapping; không có Collision Monitor. Không chạy keyboard_direct.py đồng thời.</small>
      </div>
    </div>
    <div class="card" style="height: min(72vh, 760px); min-height:360px;">
      <h3>OccupancyGrid · hệ tọa độ map</h3>
      <div class="legend"><span>Trắng: trống</span><span>Đen: vật cản</span><span>Xám: chưa biết</span><span style="color:#f38ba8;">● LiDAR</span><span style="color:#a6e3a1;">━ Path A*</span><span style="color:#89b4fa;">▲ AGV</span></div>
      <canvas id="liveCanvas" style="min-height:0; flex:1; width:100%; touch-action:none; cursor:crosshair;"></canvas>
      <div id="liveStatus" role="status" style="padding-top:6px;font-size:12px;color:#a6adc8;">Chờ dữ liệu ROS2.</div>
    </div>
    <div class="control-bar" style="margin-top:10px;">
      <strong style="color:#f9e2af;">Điều hướng (Gazebo)</strong>
      <span>Click ô trống để chọn tọa độ; kéo chuột để chọn hướng.</span>
      <label>Yaw (độ): <input id="navYaw" type="number" value="0" min="-180" max="180" step="5" style="width:80px;" oninput="drawLive()"></label>
      <span id="navTarget">Chưa chọn điểm.</span>
      <button class="btn" id="navSend" onclick="navPost('goal')">Gửi Goal</button>
      <button class="btn" id="navPose" onclick="navPost('initialpose')">Đặt vị trí đầu</button>
      <button class="btn-clear" id="navCancel" onclick="navPost('cancel')">Hủy Goal web</button>
      <span id="navStatus" role="status">Chờ trạng thái Nav2</span>
    </div>
    <div class="control-bar" style="margin-top:10px;">
      <strong style="color:#f9e2af;">Định vị lại (AMCL hỗ trợ)</strong>
      <button class="btn" style="background:#89b4fa;" id="amclSearch" onclick="amclPost('search')">Tự động tìm vị trí</button>
      <button class="btn" id="amclApply" onclick="amclPost('apply')" disabled>Áp dụng vị trí đề xuất</button>
      <button id="amclExport" onclick="amclPost('export')">Tạo ảnh AMCL</button>
      <button id="amclDiscard" onclick="amclCandidate=null;drawLive();amclButtons()" disabled>Bỏ đề xuất</button>
      <span id="amclStatus" role="status">Chỉ dùng khi mất định vị. Xe đứng yên, hủy goal trước.</span>
      <small>AMCL không điều khiển xe và không phát TF. Mũi tên tím là vị trí đề xuất. Chỉ xác nhận khi đúng thực tế. Tạo ảnh chỉ khi map và định vị đang đúng.</small>
    </div>

    <small style="color:#f9e2af;">Mapping hiện không có Collision Monitor. Chỉ thử trong Gazebo, không dùng trên xe thật. Không chạy keyboard_direct.py cùng lúc. Ngắt WASD và chờ xe đứng yên trước khi lưu hoặc đổi map.</small><br>
    <small>Chỉ mô phỏng. Thoát keyboard và không gửi goal từ RViz đồng thời. Hủy goal không phải nút dừng khẩn cấp. Path là kế hoạch gần nhất, không phải xác nhận đường an toàn. LiDAR chưa bù chuyển động từng tia.</small>
  </div>

<script>
  const maxPts = 160;
  const palette = ['#f9e2af', '#89b4fa', '#a6e3a1', '#f38ba8', '#cba6f7', '#fab387'];
  let activeTab = 'tab_pid';
  let timeHistory = [];
  let logCSV = [];

  let pidVSeries = [
    { label: 'Vận tốc đặt (v_ref)', color: '#f9e2af', data: [], show: true },
    { label: 'Vận tốc thực (v_odom)', color: '#89b4fa', data: [], show: true }
  ];
  let pidYawSeries = [
    { label: 'Heading đặt (yaw_ref)', color: '#f9e2af', data: [], show: true },
    { label: 'Heading thực (yaw_odom)', color: '#a6e3a1', data: [], show: true }
  ];
  let pidWSeries = [
    { label: 'Vận tốc góc đặt (w_ref)', color: '#f9e2af', data: [], show: true },
    { label: 'Vận tốc góc thực (w_odom)', color: '#cba6f7', data: [], show: true }
  ];
  let pidErrSeries = [
    { label: 'Sai số vận tốc dài e_v (m/s)', color: '#f38ba8', data: [], show: true },
    { label: 'Sai số vận tốc góc e_w (rad/s)', color: '#fab387', data: [], show: true }
  ];

  let ekfXSeries = [
    { label: 'X Odom (/odom)', color: '#f38ba8', data: [], show: true },
    { label: 'X EKF (/odometry/filtered)', color: '#89b4fa', data: [], show: true }
  ];
  let ekfYSeries = [
    { label: 'Y Odom (/odom)', color: '#f38ba8', data: [], show: true },
    { label: 'Y EKF (/odometry/filtered)', color: '#a6e3a1', data: [], show: true }
  ];
  let ekfYawSeries = [
    { label: 'Yaw Odom (/odom)', color: '#f38ba8', data: [], show: true },
    { label: 'Yaw EKF (/odometry/filtered)', color: '#f9e2af', data: [], show: true }
  ];
  let ekfVxSeries = [
    { label: 'Vx Odom (/odom)', color: '#f38ba8', data: [], show: true },
    { label: 'Vx EKF (/odometry/filtered)', color: '#89b4fa', data: [], show: true }
  ];
  let ekfWzSeries = [
    { label: 'ωz IMU (/imu)', color: '#cba6f7', data: [], show: true },
    { label: 'ωz EKF (/odometry/filtered)', color: '#a6e3a1', data: [], show: true }
  ];

  let trajData = [
    { label: 'Odom (/odom)', color: '#f38ba8', pts: [], show: true },
    { label: 'EKF (/odometry/filtered)', color: '#89b4fa', pts: [], show: true },
    { label: 'SLAM (TF:map->base_footprint)', color: '#a6e3a1', pts: [], show: true },
    { label: 'A* Path (/plan)', color: '#f9e2af', pts: [], show: true }
  ];
  let slamCteSeries = [
    { label: 'Sai số lệch quỹ đạo A* - CTE (m)', color: '#f38ba8', data: [], show: true },
    { label: 'Khoảng cách tới đích Goal (m)', color: '#f9e2af', data: [], show: true }
  ];
  let slamYawSeries = [
    { label: 'Yaw Odom', color: '#f38ba8', data: [], show: true },
    { label: 'Yaw EKF', color: '#89b4fa', data: [], show: true },
    { label: 'Yaw SLAM', color: '#a6e3a1', data: [], show: true }
  ];

  let customSeries = [
    { label: '/cmd_vel [v]', topic: '/cmd_vel', field: 'v', color: '#f9e2af', data: [], show: true },
    { label: '/odom [v]', topic: '/odom', field: 'v', color: '#89b4fa', data: [], show: true }
  ];

  function switchTab(tabId, btn) {
    if (tabId!=='tab_live' && (manualToken||manualArming)) stopManual();
    activeTab = tabId;
    document.querySelectorAll('.tab-panel').forEach(p => p.classList.remove('active'));
    document.querySelectorAll('.tab-btn').forEach(b => b.classList.remove('active'));
    document.getElementById(tabId).classList.add('active');
    btn.classList.add('active');
    redrawAll();
  }

  function bindLegend(elId, arr) {
    const el = document.getElementById(elId);
    if (!el) return;
    el.innerHTML = '';
    arr.forEach(s => {
      const sp = document.createElement('span');
      sp.style.opacity = s.show ? '1.0' : '0.35';
      sp.innerHTML = `<i class="dot" style="background:${s.color}"></i>${s.label}`;
      sp.onclick = () => { s.show = !s.show; bindLegend(elId, arr); redrawAll(); };
      el.appendChild(sp);
    });
  }

  function renderAllLegends() {
    bindLegend('leg_pid_v', pidVSeries);
    bindLegend('leg_pid_yaw', pidYawSeries);
    bindLegend('leg_pid_w', pidWSeries);
    bindLegend('leg_pid_err', pidErrSeries);

    bindLegend('leg_ekf_x', ekfXSeries);
    bindLegend('leg_ekf_y', ekfYSeries);
    bindLegend('leg_ekf_yaw', ekfYawSeries);
    bindLegend('leg_ekf_vx', ekfVxSeries);
    bindLegend('leg_ekf_wz', ekfWzSeries);

    bindLegend('leg_traj', trajData);
    bindLegend('leg_slam_cte', slamCteSeries);
    bindLegend('leg_slam_yaw', slamYawSeries);

    bindLegend('leg_custom', customSeries);
  }
  renderAllLegends();

  function updatePidLabels() {
    const refT = document.getElementById('pidRefTopic').value || '/cmd_vel';
    const fbT  = document.getElementById('pidFbTopic').value || '/odom';
    pidVSeries[0].label = `Đặt: ${refT} [v]`;
    pidVSeries[1].label = `Thực: ${fbT} [v]`;
    pidYawSeries[1].label = `Thực: ${fbT} [yaw]`;
    pidWSeries[0].label = `Đặt: ${refT} [w]`;
    pidWSeries[1].label = `Thực: ${fbT} [w]`;
    renderAllLegends();
  }

  function updateEkfLabels() {
    const odomT = document.getElementById('ekfOdomTopic').value || '/odom';
    const imuT  = document.getElementById('ekfImuTopic').value || '/imu';
    const ekfT  = document.getElementById('ekfFilteredTopic').value || '/odometry/filtered';

    ekfXSeries[0].label = `X Odom (${odomT})`;
    ekfXSeries[1].label = `X EKF (${ekfT})`;
    ekfYSeries[0].label = `Y Odom (${odomT})`;
    ekfYSeries[1].label = `Y EKF (${ekfT})`;
    ekfYawSeries[0].label = `Yaw Odom (${odomT})`;
    ekfYawSeries[1].label = `Yaw EKF (${ekfT})`;
    ekfVxSeries[0].label = `Vx Odom (${odomT})`;
    ekfVxSeries[1].label = `Vx EKF (${ekfT})`;
    ekfWzSeries[0].label = `ωz IMU (${imuT})`;
    ekfWzSeries[1].label = `ωz EKF (${ekfT})`;
    renderAllLegends();
  }

  function updateSlamLabels() {
    const odomT = document.getElementById('slamOdomTopic').value || '/odom';
    const ekfT  = document.getElementById('slamEkfTopic').value || '/odometry/filtered';
    const slamT = document.getElementById('slamPoseTopic').value || 'TF:map->base_footprint';
    const pathT = document.getElementById('slamPathTopic').value || '/plan';

    trajData[0].label = `Odom (${odomT})`;
    trajData[1].label = `EKF (${ekfT})`;
    trajData[2].label = `SLAM (${slamT})`;
    trajData[3].label = `A* Path (${pathT})`;

    slamYawSeries[0].label = `Yaw Odom (${odomT})`;
    slamYawSeries[1].label = `Yaw EKF (${ekfT})`;
    slamYawSeries[2].label = `Yaw SLAM (${slamT})`;
    renderAllLegends();
  }

  async function syncYawRef() {
    await fetch('/api/sync_yaw');
  }

  async function refreshTopics() {
    try {
      const res = await fetch('/api/topics');
      const data = await res.json();
      const topics = data.topics || [];
      const pathTopics = data.path_topics || [];

      const selectors = [
        { id: 'pidRefTopic', def: '/cmd_vel' },
        { id: 'pidFbTopic', def: '/odom' },
        { id: 'ekfOdomTopic', def: '/odom' },
        { id: 'ekfImuTopic', def: '/imu' },
        { id: 'ekfFilteredTopic', def: '/odometry/filtered' },
        { id: 'slamOdomTopic', def: '/odom' },
        { id: 'slamEkfTopic', def: '/odometry/filtered' },
        { id: 'slamPoseTopic', def: 'TF:map->base_footprint' },
        { id: 'customTopicSelect', def: '/odom' }
      ];

      selectors.forEach(selObj => {
        const sel = document.getElementById(selObj.id);
        if (!sel) return;
        const cur = sel.value || selObj.def;
        sel.innerHTML = '';
        topics.forEach(t => {
          const opt = document.createElement('option');
          opt.value = t.name;
          const icon = t.hz > 0 ? `🟢 (${t.hz.toFixed(1)}Hz)` : `⚪ (0Hz)`;
          opt.text = `${icon} ${t.name} [${t.type.split('/').pop()}]`;
          sel.appendChild(opt);
        });
        if ([...sel.options].some(o => o.value === cur)) sel.value = cur;
      });

      const pathSel = document.getElementById('slamPathTopic');
      if (pathSel) {
        const curPath = pathSel.value || '/plan';
        pathSel.innerHTML = '';
        pathTopics.forEach(pt => {
          const opt = document.createElement('option');
          opt.value = pt.name;
          const status = pt.pts > 0 ? `🟢 (${pt.pts} điểm)` : `⚪ (Chờ đường đi)`;
          opt.text = `${status} ${pt.name} [Path]`;
          pathSel.appendChild(opt);
        });
        if ([...pathSel.options].some(o => o.value === curPath)) pathSel.value = curPath;
      }

      updatePidLabels();
      updateEkfLabels();
      updateSlamLabels();
    } catch (e) {}
  }

  function addCustomSeries() {
    const topic = document.getElementById('customTopicSelect').value;
    const field = document.getElementById('customFieldSelect').value;
    if (!topic) return;
    const label = `${topic} [${field}]`;
    if (customSeries.some(s => s.label === label)) return;
    const color = palette[customSeries.length % palette.length];
    customSeries.push({ label, topic, field, color, data: new Array(timeHistory.length).fill(0), show: true });
    renderAllLegends();
  }

  function resetCustomSeries() {
    customSeries = [];
    renderAllLegends();
    redrawAll();
  }

  function drawLinePlot(canvasId, seriesArr, dashedFirst=false) {
    const canvas = document.getElementById(canvasId);
    if (!canvas || canvas.clientWidth === 0) return;
    const ctx = canvas.getContext('2d');
    canvas.width = canvas.clientWidth;
    canvas.height = canvas.clientHeight;
    const W = canvas.width, H = canvas.height;
    const padL = 50, padR = 12, padT = 12, padB = 22;
    ctx.clearRect(0, 0, W, H);

    let minY = -0.5, maxY = 0.5;
    let allVals = [];
    seriesArr.forEach(s => { if (s.show) allVals.push(...s.data); });
    if (allVals.length > 0) {
      minY = Math.min(...allVals);
      maxY = Math.max(...allVals);
      if (Math.abs(maxY - minY) < 0.2) { maxY += 0.5; minY -= 0.5; }
      else { const m = (maxY - minY) * 0.12; maxY += m; minY -= m; }
    }

    ctx.strokeStyle = '#313244';
    ctx.fillStyle = '#a6adc8';
    ctx.font = '11px monospace';
    for (let i = 0; i <= 4; i++) {
      const y = padT + (H - padT - padB) * (i / 4);
      const val = maxY - (maxY - minY) * (i / 4);
      ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(W - padR, y); ctx.stroke();
      ctx.fillText(val.toFixed(2), 4, y + 4);
    }

    seriesArr.forEach((s, idx) => {
      if (!s.show || s.data.length < 2) return;
      ctx.strokeStyle = s.color;
      ctx.lineWidth = idx === 0 ? 1.8 : 2.2;
      if (dashedFirst && idx === 0) ctx.setLineDash([6, 3]); else ctx.setLineDash([]);
      ctx.beginPath();
      for (let i = 0; i < s.data.length; i++) {
        const x = padL + ((W - padL - padR) * i) / (maxPts - 1);
        const y = padT + (H - padT - padB) * (1 - (s.data[i] - minY) / (maxY - minY));
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.setLineDash([]);
    });
  }

  function drawTrajPlot(canvasId) {
    const canvas = document.getElementById(canvasId);
    if (!canvas || canvas.clientWidth === 0) return;
    const ctx = canvas.getContext('2d');
    canvas.width = canvas.clientWidth;
    canvas.height = canvas.clientHeight;
    const W = canvas.width, H = canvas.height;
    const pad = 38;
    ctx.clearRect(0, 0, W, H);

    let allX = [-2, 2], allY = [-2, 2];
    trajData.forEach(t => { if (t.show) t.pts.forEach(p => { allX.push(p.x); allY.push(p.y); }); });
    const minX = Math.min(...allX) - 0.5, maxX = Math.max(...allX) + 0.5;
    const minY = Math.min(...allY) - 0.5, maxY = Math.max(...allY) + 0.5;

    ctx.strokeStyle = '#313244';
    ctx.fillStyle = '#a6adc8';
    ctx.font = '11px monospace';
    for (let i = 0; i <= 4; i++) {
      const y = pad + (H - 2 * pad) * (i / 4);
      ctx.beginPath(); ctx.moveTo(pad, y); ctx.lineTo(W - pad, y); ctx.stroke();
      ctx.fillText((maxY - (maxY - minY) * (i / 4)).toFixed(1), 4, y + 4);

      const x = pad + (W - 2 * pad) * (i / 4);
      ctx.beginPath(); ctx.moveTo(x, pad); ctx.lineTo(x, H - pad); ctx.stroke();
      ctx.fillText((minX + (maxX - minX) * (i / 4)).toFixed(1), x - 10, H - 8);
    }

    trajData.forEach((t, idx) => {
      if (!t.show || t.pts.length === 0) return;
      ctx.strokeStyle = t.color;
      ctx.lineWidth = idx === 3 ? 2.2 : 2.0;
      if (idx === 3) ctx.setLineDash([5, 4]); else ctx.setLineDash([]);
      ctx.beginPath();
      t.pts.forEach((p, i) => {
        const px = pad + ((p.x - minX) / (maxX - minX)) * (W - 2 * pad);
        const py = pad + (1 - (p.y - minY) / (maxY - minY)) * (H - 2 * pad);
        if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      });
      ctx.stroke();
      ctx.setLineDash([]);

      const last = t.pts[t.pts.length - 1];
      const lx = pad + ((last.x - minX) / (maxX - minX)) * (W - 2 * pad);
      const ly = pad + (1 - (last.y - minY) / (maxY - minY)) * (H - 2 * pad);
      ctx.fillStyle = t.color;
      ctx.beginPath();
      ctx.arc(lx, ly, idx === 3 ? 5 : 4, 0, Math.PI * 2);
      ctx.fill();
    });
  }

  function redrawAll() {
    if (activeTab === 'tab_pid') {
      drawLinePlot('c_pid_v', pidVSeries, true);
      drawLinePlot('c_pid_yaw', pidYawSeries, true);
      drawLinePlot('c_pid_w', pidWSeries, true);
      drawLinePlot('c_pid_err', pidErrSeries, false);
    } else if (activeTab === 'tab_ekf') {
      drawLinePlot('c_ekf_x', ekfXSeries, true);
      drawLinePlot('c_ekf_y', ekfYSeries, true);
      drawLinePlot('c_ekf_yaw', ekfYawSeries, true);
      drawLinePlot('c_ekf_vx', ekfVxSeries, true);
      drawLinePlot('c_ekf_wz', ekfWzSeries, true);
    } else if (activeTab === 'tab_slam') {
      drawTrajPlot('c_traj');
      drawLinePlot('c_slam_cte', slamCteSeries, false);
      drawLinePlot('c_slam_yaw', slamYawSeries, false);
    } else if (activeTab === 'tab_custom') {
      drawLinePlot('c_custom', customSeries, false);
    }
  }

  function pushVal(arr, val) {
    arr.push(val);
    if (arr.length > maxPts) arr.shift();
  }

  function calcPathMetrics(rx, ry, pathPts) {
    if (!pathPts || pathPts.length === 0) {
      return { length: 0.0, distGoal: 0.0, cte: 0.0, count: 0 };
    }
    let totalLen = 0.0;
    let minDist = Infinity;
    for (let i = 0; i < pathPts.length; i++) {
      const d = Math.hypot(pathPts[i].x - rx, pathPts[i].y - ry);
      if (d < minDist) minDist = d;
      if (i > 0) {
        totalLen += Math.hypot(pathPts[i].x - pathPts[i-1].x, pathPts[i].y - pathPts[i-1].y);
      }
    }
    const goal = pathPts[pathPts.length - 1];
    const distGoal = Math.hypot(goal.x - rx, goal.y - ry);
    return { length: totalLen, distGoal: distGoal, cte: minDist, count: pathPts.length };
  }

  async function loop() {
    try {
      const res = await fetch('/api/data');
      const d = await res.json();

      const badge = document.getElementById('connBadge');
      const banner = document.getElementById('alertBanner');

      if (!d.model_connected) {
        badge.className = 'conn-badge conn-lost';
        badge.innerText = `⚠ MẤT KẾT NỐI MÔ HÌNH (0 Hz)`;
        banner.style.display = 'block';
        return;
      }

      badge.className = 'conn-badge conn-ok';
      badge.innerText = `● ĐÃ KẾT NỐI MÔ HÌNH (Odom: ${d.hz.odom.toFixed(1)}Hz | EKF: ${d.hz.ekf.toFixed(1)}Hz)`;
      banner.style.display = 'none';

      const tp = d.topics;
      const defaultObj = {x:0, y:0, yaw:0, v:0, vy:0, w:0, cov_x:0, cov_y:0, cov_yaw:0, cov_vx:0};

      // --- 1. TAB PID ---
      const refTopic = document.getElementById('pidRefTopic').value || '/cmd_vel';
      const fbTopic  = document.getElementById('pidFbTopic').value || '/odom';
      const yawMode  = document.getElementById('pidYawRefMode').value;

      const refObj = tp[refTopic] || defaultObj;
      const fbObj  = tp[fbTopic]  || defaultObj;

      let yawRef = d.integrated_yaw_ref;
      if (yawMode === 'goal_pose') yawRef = d.goal_yaw_ref;
      else if (yawMode === 'ref_topic') yawRef = refObj.yaw;

      const ev = refObj.v - fbObj.v;
      const ew = refObj.w - fbObj.w;
      let eyaw = yawRef - fbObj.yaw;
      while (eyaw > 180) eyaw -= 360;
      while (eyaw < -180) eyaw += 360;

      document.getElementById('kpi_pid_v').innerText   = `Đặt: ${refObj.v.toFixed(2)} | Thực: ${fbObj.v.toFixed(2)} m/s`;
      document.getElementById('kpi_pid_yaw').innerText = `Đặt: ${yawRef.toFixed(1)}° | Thực: ${fbObj.yaw.toFixed(1)}°`;
      document.getElementById('kpi_pid_w').innerText   = `Đặt: ${refObj.w.toFixed(2)} | Thực: ${fbObj.w.toFixed(2)} rad/s`;
      document.getElementById('kpi_pid_err').innerText = `e_v: ${ev.toFixed(3)} m/s | e_yaw: ${eyaw.toFixed(1)}°`;

      pushVal(timeHistory, d.time);
      pushVal(pidVSeries[0].data, refObj.v);
      pushVal(pidVSeries[1].data, fbObj.v);
      pushVal(pidYawSeries[0].data, yawRef);
      pushVal(pidYawSeries[1].data, fbObj.yaw);
      pushVal(pidWSeries[0].data, refObj.w);
      pushVal(pidWSeries[1].data, fbObj.w);
      pushVal(pidErrSeries[0].data, ev);
      pushVal(pidErrSeries[1].data, ew);

      // --- 2. TAB EKF (5 ĐỒ THỊ) ---
      const ekfOdomT = document.getElementById('ekfOdomTopic').value || '/odom';
      const ekfImuT  = document.getElementById('ekfImuTopic').value || '/imu';
      const ekfFiltT = document.getElementById('ekfFilteredTopic').value || '/odometry/filtered';

      const odomData = tp[ekfOdomT] || defaultObj;
      const imuData  = tp[ekfImuT]  || defaultObj;
      const ekfData  = tp[ekfFiltT] || defaultObj;

      pushVal(ekfXSeries[0].data, odomData.x);
      pushVal(ekfXSeries[1].data, ekfData.x);
      pushVal(ekfYSeries[0].data, odomData.y);
      pushVal(ekfYSeries[1].data, ekfData.y);
      pushVal(ekfYawSeries[0].data, odomData.yaw);
      pushVal(ekfYawSeries[1].data, ekfData.yaw);
      pushVal(ekfVxSeries[0].data, odomData.v);
      pushVal(ekfVxSeries[1].data, ekfData.v);
      pushVal(ekfWzSeries[0].data, imuData.w);
      pushVal(ekfWzSeries[1].data, ekfData.w);

      document.getElementById('kpi_ekf_pos').innerText =
        `Odom:(${odomData.x.toFixed(2)}, ${odomData.y.toFixed(2)}) | EKF:(${ekfData.x.toFixed(2)}, ${ekfData.y.toFixed(2)})`;
      document.getElementById('kpi_ekf_yaw').innerText =
        `Yaw: ${odomData.yaw.toFixed(1)}° vs ${ekfData.yaw.toFixed(1)}° | Vy: ${ekfData.vy.toFixed(3)} m/s`;
      document.getElementById('kpi_ekf_cov').innerText =
        `cov[0]:${ekfData.cov_x.toExponential(1)} [7]:${ekfData.cov_y.toExponential(1)} [35]:${ekfData.cov_yaw.toExponential(1)}`;
      document.getElementById('kpi_ekf_hz').innerText =
        `Odom: ${d.hz.odom.toFixed(1)}Hz | IMU: ${d.hz.imu.toFixed(1)}Hz | EKF: ${d.hz.ekf.toFixed(1)}Hz`;

      // --- 3. TAB SLAM & A* ---
      const sOdomT = document.getElementById('slamOdomTopic').value || '/odom';
      const sEkfT  = document.getElementById('slamEkfTopic').value || '/odometry/filtered';
      const sPoseT = document.getElementById('slamPoseTopic').value || 'TF:map->base_footprint';
      const sPathT = document.getElementById('slamPathTopic').value || '/plan';

      const sOdom = tp[sOdomT] || defaultObj;
      const sEkf  = tp[sEkfT]  || defaultObj;
      const sSlam = tp[sPoseT] || defaultObj;
      const activePlan = (d.plans && d.plans[sPathT]) ? d.plans[sPathT] : [];

      trajData[0].pts.push({x: sOdom.x, y: sOdom.y});
      trajData[1].pts.push({x: sEkf.x, y: sEkf.y});
      trajData[2].pts.push({x: sSlam.x, y: sSlam.y});
      if (trajData[0].pts.length > 400) {
        trajData[0].pts.shift(); trajData[1].pts.shift(); trajData[2].pts.shift();
      }
      trajData[3].pts = activePlan;

      const pm = calcPathMetrics(sSlam.x, sSlam.y, activePlan);
      pushVal(slamCteSeries[0].data, pm.cte);
      pushVal(slamCteSeries[1].data, pm.distGoal);

      pushVal(slamYawSeries[0].data, sOdom.yaw);
      pushVal(slamYawSeries[1].data, sEkf.yaw);
      pushVal(slamYawSeries[2].data, sSlam.yaw);

      const diffSlamEkf  = Math.hypot(sSlam.x - sEkf.x, sSlam.y - sEkf.y);
      const diffSlamOdom = Math.hypot(sSlam.x - sOdom.x, sSlam.y - sOdom.y);

      document.getElementById('kpi_slam_pose').innerText =
        `X: ${sSlam.x.toFixed(2)} | Y: ${sSlam.y.toFixed(2)} | Yaw: ${sSlam.yaw.toFixed(1)}°`;
      document.getElementById('kpi_slam_path').innerText =
        `Số điểm: ${pm.count} | Chiều dài: ${pm.length.toFixed(2)} m`;
      document.getElementById('kpi_slam_goal').innerText =
        `Cách đích: ${pm.distGoal.toFixed(2)} m | CTE: ${pm.cte.toFixed(3)} m`;
      document.getElementById('kpi_slam_diff').innerText =
        `${diffSlamEkf.toFixed(3)} m / ${diffSlamOdom.toFixed(3)} m`;

      // --- 4. TAB ĐỒ THỊ TÙY CHỈNH ---
      customSeries.forEach(s => {
        const val = (tp[s.topic] && tp[s.topic][s.field] !== undefined) ? tp[s.topic][s.field] : 0;
        pushVal(s.data, val);
      });

      redrawAll();

      logCSV.push([
        d.time.toFixed(2),
        refObj.v.toFixed(4), odomData.v.toFixed(4), ekfData.v.toFixed(4),
        odomData.x.toFixed(4), ekfData.x.toFixed(4), sSlam.x.toFixed(4),
        odomData.y.toFixed(4), ekfData.y.toFixed(4), sSlam.y.toFixed(4),
        yawRef.toFixed(2), odomData.yaw.toFixed(2), ekfData.yaw.toFixed(2), sSlam.yaw.toFixed(2),
        refObj.w.toFixed(4), imuData.w.toFixed(4), ekfData.w.toFixed(4),
        pm.cte.toFixed(4), pm.distGoal.toFixed(4)
      ]);
    } catch (e) {
      const badge = document.getElementById('connBadge');
      badge.className = 'conn-badge conn-lost';
      badge.innerText = '⚠ NODE PYTHON ĐÃ DỪNG';
    }
  }

  function clearAll() {
    timeHistory = [];
    logCSV = [];
    [pidVSeries, pidYawSeries, pidWSeries, pidErrSeries,
     ekfXSeries, ekfYSeries, ekfYawSeries, ekfVxSeries, ekfWzSeries,
     slamCteSeries, slamYawSeries, customSeries].forEach(g => g.forEach(s => s.data = []));
    trajData.forEach(t => t.pts = []);
    redrawAll();
  }

  function exportCSV() {
    let csv = "time,v_ref,vx_odom,vx_ekf,x_odom,x_ekf,x_slam,y_odom,y_ekf,y_slam,yaw_ref_deg,yaw_odom_deg,yaw_ekf_deg,yaw_slam_deg,w_ref,wz_imu,wz_ekf,astar_cte_m,astar_goal_dist_m\\n";
    logCSV.forEach(r => { csv += r.join(",") + "\\n"; });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(new Blob([csv], { type: 'text/csv' }));
    a.download = 'ros2_pid_ekf_slam_data.csv';
    a.click();
  }

  let savedMapEntries = [];
  let mapBusy = false;
  let mapModeValue = '';
  let mapRefreshBusy = false;
  let modeSwitchAllowed = false;
  let managerBusy = false;

  function updateMapSaveButton() {
    const busy = mapBusy || mapRefreshBusy || managerBusy;
    document.getElementById('saveMapBtn').disabled = busy || mapModeValue !== 'mapping';
    document.getElementById('newMapBtn').disabled = busy || !modeSwitchAllowed;
    document.getElementById('loadMapBtn').disabled = busy || !modeSwitchAllowed || !document.getElementById('savedMaps').value;
  }

  function showSelectedMap() {
    const name = document.getElementById('savedMaps').value;
    const item = savedMapEntries.find(m => m.name === name);
    document.getElementById('mapSelected').textContent = item ? item.path : 'Chưa có bản đồ hợp lệ.';
    updateMapSaveButton();
  }

  async function refreshMaps() {
    if (mapRefreshBusy) return;
    mapRefreshBusy = true;
    updateMapSaveButton();
    try {
      const response = await fetch('/api/maps', {cache: 'no-store'});
      const d = await response.json();
      if (!response.ok || !d.ok) throw new Error(d.message || 'Không đọc được danh sách map');
      mapModeValue = d.mode || '';
      const manager = d.manager || {};
      modeSwitchAllowed = !!manager.enabled && !manager.external;
      managerBusy = !!manager.busy;
      document.getElementById('managerStatus').textContent = manager.message || '';
      document.getElementById('mapMode').textContent = 'SLAM: ' + (d.mode || 'Không xác định') + (d.active_map ? ' | Map: ' + d.active_map : '');
      document.getElementById('mapsDirectory').textContent = d.directory;
      const select = document.getElementById('savedMaps');
      const previous = select.value;
      savedMapEntries = d.maps;
      select.replaceChildren();
      for (const m of d.maps) {
        const option = document.createElement('option');
        option.value = m.name;
        option.textContent = m.name;
        select.appendChild(option);
      }
      if (d.maps.some(m => m.name === previous)) select.value = previous;
      showSelectedMap();
    } catch (e) {
      mapModeValue = '';
      modeSwitchAllowed = false;
      document.getElementById('mapMode').textContent = 'Không đọc được trạng thái SLAM';
      document.getElementById('mapStatus').textContent = e.message;
    } finally {
      mapRefreshBusy = false;
      updateMapSaveButton();
    }
  }

  async function saveMap() {
    if (mapBusy || mapModeValue !== 'mapping') return;
    const name = document.getElementById('mapName').value.trim();
    const status = document.getElementById('mapStatus');
    if (!/^[A-Za-z0-9_-]{1,64}$/.test(name)) {
      status.textContent = 'Tên map không hợp lệ.';
      return;
    }
    mapBusy = true;
    updateMapSaveButton();
    status.textContent = 'Đang lưu Pose Graph...';
    try {
      const response = await fetch('/api/map/save', {
        method: 'POST', headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({name})
      });
      const d = await response.json();
      if (!response.ok || !d.ok) throw new Error(d.message || 'Lưu map thất bại');
      status.textContent = d.message;
      await refreshMaps();
      document.getElementById('savedMaps').value = name;
      showSelectedMap();
    } catch (e) {
      status.textContent = e.message;
    } finally {
      mapBusy = false;
      updateMapSaveButton();
    }
  }

  async function switchAgvMode(mode) {
    if (mapBusy || managerBusy || !modeSwitchAllowed) return;
    const name = document.getElementById('savedMaps').value;
    if (mode === 'localization' && !name) return;
    const message = mode === 'mapping' ? 'Quét map mới? Hãy lưu map hiện tại nếu cần.' : 'Nạp map ' + name + '?';
    if (!confirm(message + '\\nChỉ tiếp tục khi đã hủy goal, dừng xe và đóng teleop.')) return;
    mapBusy = true;
    updateMapSaveButton();
    const status = document.getElementById('mapStatus');
    status.textContent = 'Đang chuyển chế độ. Không điều khiển xe...';
    liveMap=null;liveImage=null;liveScene=null;navTarget=null;navView=null;amclCandidate=null;
    try {
      const res = await fetch('/api/mode', {
        method: 'POST', headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({mode, name})
      });
      const d = await res.json();
      if (!res.ok || !d.ok) throw new Error(d.message || 'Không chuyển được chế độ');
      status.textContent = d.message;
    } catch (e) {
      status.textContent = e.message;
    } finally {
      mapBusy = false;
      await refreshMaps();
      updateMapSaveButton();
    }
  }


  let liveMap = null, liveImage = null, liveScene = null, liveBusy = false;
  let liveZoom = 1, liveLast = 0;
  let navTarget=null, navView=null, navBusy=false, navState=null, navPollBusy=false;
  let amclCandidate=null, amclBusy=false;
  function amclButtons(){
    const idle=navState&&navState.enabled&&!navState.can_cancel&&!manualToken&&!manualArming&&!navBusy;
    document.getElementById('amclSearch').disabled=!(idle&&liveMap&&!amclBusy);
    document.getElementById('amclExport').disabled=!(idle&&liveMap&&!amclBusy);
    document.getElementById('amclApply').disabled=!(idle&&amclCandidate&&!amclBusy);
    document.getElementById('amclDiscard').disabled=!amclCandidate||amclBusy;
  }
  async function amclPost(kind){
    if(amclBusy)return;
    let body={};
    if(kind==='apply'){
      if(!amclCandidate||!confirm('Vị trí và hướng mũi tên tím đúng với vị trí thực tế của AGV? Áp dụng cho SLAM?'))return;
      body={token:amclCandidate.token,confirmed:true};
    }else if(kind==='export'){
      if(!confirm('Chỉ tạo ảnh tham chiếu nếu bản đồ và vị trí robot đang đúng. Xác nhận?'))return;
      body={confirmed:true};
    }else{
      if(!confirm('Xe đứng yên, đã hủy goal và đóng teleop? AMCL tìm vị trí nhưng không tự di chuyển.'))return;
      amclCandidate=null;
    }
    amclBusy=true;navButtons();
    const status=document.getElementById('amclStatus');status.textContent=kind==='search'?'AMCL đang tìm vị trí, không điều khiển xe...':'Đang xử lý...';
    try{
      const r=await fetch('/api/amcl/'+kind,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
      const d=await r.json();if(!r.ok||!d.ok)throw new Error(d.message||'AMCL thất bại');
      if(kind==='search'){
        amclCandidate=d;
        status.textContent=d.message+' X='+d.x.toFixed(2)+' Y='+d.y.toFixed(2)+' Yaw='+(d.yaw*180/Math.PI).toFixed(1)+'°';
      }else{if(kind==='apply')amclCandidate=null;status.textContent=d.message;}
    }catch(e){status.textContent=e.message;if(kind==='apply')amclCandidate=null;}
    finally{amclBusy=false;drawLive();navButtons();}
  }
  function navButtons(){
    const valid=!!(navTarget&&liveMap&&navTarget.rev===liveMap.rev&&liveScene&&liveScene.robot&&liveScene.scan&&performance.now()-liveLast<2000);
    const idle=navState&&navState.enabled&&!navState.can_cancel&&!manualToken&&!manualArming;
    document.getElementById('navSend').disabled=!(valid&&idle&&!navBusy&&!amclBusy&&!amclCandidate);
    document.getElementById('navPose').disabled=!(valid&&idle&&!navBusy&&!amclBusy);
    document.getElementById('navCancel').disabled=!(navState&&navState.can_cancel&&!navBusy);
    amclButtons();
    document.getElementById('navTarget').textContent=valid?'X: '+navTarget.x.toFixed(2)+' Y: '+navTarget.y.toFixed(2):'Chưa chọn điểm hoặc map đã đổi.';
  }
  async function pollNav(){
    if(activeTab!=='tab_live'||navPollBusy||navBusy)return;
    navPollBusy=true;
    try{
      const r=await fetch('/api/nav/status',{cache:'no-store',signal:AbortSignal.timeout(2500)});
      if(!r.ok)throw new Error('API không phản hồi');
      navState=await r.json();
      document.getElementById('navStatus').textContent=navState.message+(navState.distance!==null&&navState.can_cancel?' | Còn '+navState.distance.toFixed(2)+' m':'');
    }catch(e){navState=null;document.getElementById('navStatus').textContent='Mất trạng thái: '+e.message;}
    finally{navPollBusy=false;navButtons();}
  }
  async function navPost(kind){
    if(navBusy||amclBusy||(kind==='goal'&&amclCandidate))return;
    let body={};
    if(kind!=='cancel'){
      if(!navTarget||!liveMap||navTarget.rev!==liveMap.rev)return;
      const degrees=Number(document.getElementById('navYaw').value);
      if(!Number.isFinite(degrees)||Math.abs(degrees)>180)return alert('Yaw từ -180 đến 180 độ.');
      const text=kind==='goal'?'Xác nhận vị trí AGV và LiDAR khớp map, xe đứng yên, đã đóng keyboard/RViz teleop. Gửi goal?':'Đặt lại vị trí AGV trên map? Xe phải đứng yên; kiểm tra lại định vị sau khi đặt.';
      if(!confirm(text))return;
      body={...navTarget,yaw:degrees*Math.PI/180,confirmed:true};
    }
    navBusy=true;navButtons();
    try{
      const r=await fetch('/api/nav/'+kind,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
      const d=await r.json();
      document.getElementById('navStatus').textContent=d.message;
      if(!r.ok||!d.ok)alert(d.message||'Yêu cầu thất bại');
      if(kind==='initialpose'&&d.ok){navTarget=null;drawLive();alert(d.message);}
    }catch(e){alert('Không xác nhận được yêu cầu: '+e.message+'; kiểm tra trạng thái trước khi thử lại.');}
    finally{navBusy=false;pollNav();}
  }
  let poseDrag=null;
  const liveCanvas=document.getElementById('liveCanvas');
  function mapPoint(e,v,m){
    const rect=liveCanvas.getBoundingClientRect();
    const cx=((e.clientX-rect.left)*v.width/rect.width-v.ox)/v.scale;
    const cy=m.height-((e.clientY-rect.top)*v.height/rect.height-v.oy)/v.scale;
    const co=Math.cos(m.yaw),si=Math.sin(m.yaw);
    return {cx,cy,x:m.x+m.resolution*(co*cx-si*cy),y:m.y+m.resolution*(si*cx+co*cy),rev:m.rev};
  }
  liveCanvas.addEventListener('pointerdown',e=>{
    if(e.button!==0||!navView||!liveMap||navView.rev!==liveMap.rev||performance.now()-liveLast>2000||manualToken)return;
    const v={...navView,width:liveCanvas.width,height:liveCanvas.height},m=liveMap,p=mapPoint(e,v,m);
    if(p.cx<0||p.cy<0||p.cx>=m.width||p.cy>=m.height)return;
    if(atob(m.cells).charCodeAt(Math.floor(p.cy)*m.width+Math.floor(p.cx))>20){alert('Hãy chọn ô trống.');return;}
    document.getElementById('liveFollow').checked=false;
    navTarget={x:p.x,y:p.y,rev:p.rev};
    poseDrag={id:e.pointerId,v,m,p,startX:e.clientX,startY:e.clientY};
    liveCanvas.setPointerCapture(e.pointerId);drawLive();
  });
  function dragHeading(e){
    if(!poseDrag||poseDrag.id!==e.pointerId)return;
    if(!liveMap||liveMap.rev!==poseDrag.m.rev){poseDrag=null;navTarget=null;drawLive();return;}
    if(Math.hypot(e.clientX-poseDrag.startX,e.clientY-poseDrag.startY)<4)return;
    const q=mapPoint(e,poseDrag.v,poseDrag.m),p=poseDrag.p;
    document.getElementById('navYaw').value=(Math.atan2(q.y-p.y,q.x-p.x)*180/Math.PI).toFixed(1);
    drawLive();
  }
  liveCanvas.addEventListener('pointermove',dragHeading);
  liveCanvas.addEventListener('pointerup',e=>{dragHeading(e);poseDrag=null;});
  liveCanvas.addEventListener('pointercancel',()=>{poseDrag=null;});

  let manualToken=null,manualSeq=0,manualKey='',manualBusy=false,manualEpoch=0,manualArming=false;
  const manualStatus=document.getElementById('manualStatus');
  const manualButtons=Array.from(document.querySelectorAll('[data-manual-key]'));
  let manualPointer=null;
  function manualUI(){
    document.getElementById('manualArm').disabled=!!manualToken||manualArming;
    document.getElementById('manualStop').disabled=!manualToken&&!manualArming;
    document.getElementById('manualPadStop').disabled=!manualToken&&!manualArming;
    manualButtons.forEach(b=>{
      b.disabled=!manualToken||manualArming;
      b.classList.toggle('manual-pressed',!!manualToken&&manualKey===b.dataset.manualKey);
    });
  }
  async function manualRequest(kind,body){
    const r=await fetch('/api/manual/'+kind,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body),signal:AbortSignal.timeout(kind==='start'?8000:1000)});
    const d=await r.json();if(!r.ok||!d.ok)throw new Error(d.message||'Lỗi điều khiển tay');return d;
  }
  async function armManual(){
    if(manualToken||manualArming||activeTab!=='tab_live')return;
    // Cảnh báo mô phỏng đã hiển thị ngay trên bảng WASD; không dùng hộp thoại gây mất focus.
    manualStatus.textContent='Đang bật WASD...';
    const epoch=++manualEpoch;manualArming=true;manualUI();
    try{
      const d=await manualRequest('start',{});
      if(epoch!==manualEpoch||document.hidden||activeTab!=='tab_live'){await manualRequest('stop',{token:d.token});return;}
      // Xác nhận heartbeat trung tính trước khi cho phép bất kỳ lệnh di chuyển nào.
      try{await manualRequest('command',{token:d.token,seq:1,key:''});}
      catch(e){await manualRequest('stop',{token:d.token}).catch(()=>{});throw e;}
      if(epoch!==manualEpoch||document.hidden||activeTab!=='tab_live'||!document.hasFocus()){
        await manualRequest('stop',{token:d.token}).catch(()=>{});
        manualStatus.textContent='Đã ngắt: cửa sổ không còn focus hoặc đã đổi tab.';return;
      }
      manualToken=d.token;manualKey='';manualSeq=1;manualStatus.textContent=d.message;manualUI();
    }catch(e){manualStatus.textContent=e.message;}
    finally{manualArming=false;manualUI();}
  }
  function stopManual(message='Đã yêu cầu ngắt điều khiển tay.'){
    ++manualEpoch;
    const token=manualToken;manualToken=null;manualKey='';manualPointer=null;manualUI();
    manualStatus.textContent=message;
    if(token)manualRequest('stop',{token}).catch(()=>{if(!manualToken)manualStatus.textContent=message+' | Mất phản hồi dừng; watchdog sẽ ngắt. Kiểm tra xe.';});
  }
  async function manualPulse(){
    if(!manualToken||manualBusy)return;
    if(document.hidden||!document.hasFocus()||activeTab!=='tab_live'){stopManual('Đã ngắt: cửa sổ mất focus hoặc đổi tab.');return;}
    const token=manualToken;manualBusy=true;
    try{await manualRequest('command',{token,seq:++manualSeq,key:manualKey});}
    catch(e){if(token===manualToken)stopManual('Ngắt: '+e.message);}
    finally{manualBusy=false;}
  }
  window.addEventListener('keydown',e=>{
    if(!manualToken)return;
    if(e.code==='Space'){e.preventDefault();stopManual();return;}
    if(e.target instanceof Element && e.target.closest('input,textarea,select,[contenteditable]'))return;
    const key=({KeyW:'w',KeyA:'a',KeyS:'s',KeyD:'d'})[e.code];if(!key)return;
    e.preventDefault();if(e.repeat||manualPointer)return;manualKey=key;manualUI();manualPulse();
  });
  window.addEventListener('keyup',e=>{
    const key=({KeyW:'w',KeyA:'a',KeyS:'s',KeyD:'d'})[e.code];
    if(manualToken&&!manualPointer&&key===manualKey){manualKey='';manualUI();manualPulse();}
  });
  function releaseManualPointer(e){
    if(!manualPointer||manualPointer.id!==e.pointerId)return;
    const b=manualPointer.button;
    manualPointer=null;manualKey='';manualUI();manualPulse();
    if(b.hasPointerCapture(e.pointerId))b.releasePointerCapture(e.pointerId);
  }
  manualButtons.forEach(b=>{
    b.addEventListener('pointerdown',e=>{
      if(!manualToken||manualArming||manualPointer||manualKey||!e.isPrimary||e.button!==0)return;
      e.preventDefault();
      try{b.setPointerCapture(e.pointerId);}catch(err){return;}
      manualPointer={id:e.pointerId,button:b};
      manualKey=b.dataset.manualKey;manualUI();manualPulse();
    });
    b.addEventListener('pointermove',e=>{
      if(!manualPointer||manualPointer.id!==e.pointerId)return;
      const r=b.getBoundingClientRect();
      if(e.clientX<r.left||e.clientX>r.right||e.clientY<r.top||e.clientY>r.bottom||e.buttons===0)releaseManualPointer(e);
    });
    ['pointerup','pointercancel','lostpointercapture'].forEach(type=>b.addEventListener(type,releaseManualPointer));
    b.addEventListener('contextmenu',e=>e.preventDefault());
  });
  window.addEventListener('blur',()=>{if(manualToken||manualArming)stopManual('Đã ngắt: cửa sổ mất focus.');});
  document.addEventListener('visibilitychange',()=>{if(document.hidden&&(manualToken||manualArming))stopManual();});
  window.addEventListener('pagehide',()=>{if(manualToken||manualArming)stopManual();});
  setInterval(manualPulse,100);
  setInterval(pollNav,700);
  function installLiveMap(m) {
    const raw = atob(m.cells);
    if (raw.length !== m.width*m.height) throw new Error('Kích thước map không hợp lệ');
    const image = document.createElement('canvas');
    image.width=m.width; image.height=m.height;
    const ctx=image.getContext('2d'), pixels=ctx.createImageData(m.width,m.height);
    for(let y=0;y<m.height;y++) for(let x=0;x<m.width;x++) {
      const v=raw.charCodeAt(y*m.width+x);
      const i=4*((m.height-1-y)*m.width+x);
      const c=v===255?145:Math.round(250*(1-Math.min(v,100)/100));
      pixels.data[i]=pixels.data[i+1]=pixels.data[i+2]=c; pixels.data[i+3]=255;
    }
    ctx.putImageData(pixels,0,0); liveImage=image; liveMap=m; if(navTarget&&navTarget.rev!==m.rev)navTarget=null;
  }
  async function refreshLive() {
    if(activeTab!=='tab_live'||liveBusy) return;
    liveBusy=true;
    try {
      const res=await fetch('/api/live-map?rev='+encodeURIComponent(liveMap?liveMap.rev:-1), {cache:'no-store', signal:AbortSignal.timeout(3500)});
      if(!res.ok) throw new Error('API map không phản hồi');
      const data=await res.json();
      if(!data.ok) {liveMap=null;liveImage=null;liveScene=null;document.getElementById('liveStatus').textContent=data.message;}
      else {
        if(data.map) installLiveMap(data.map);
        liveScene=data.scene;
        document.getElementById('liveStatus').textContent=data.message;
      }
      liveLast=performance.now(); drawLive();
    } catch(e) {
      liveMap=null;liveImage=null;liveScene=null;
      document.getElementById('liveStatus').textContent='Mất dữ liệu map: '+e.message; drawLive();
    } finally {liveBusy=false;}
  }
  function drawLive() {
    if(activeTab!=='tab_live') return;
    const cv=document.getElementById('liveCanvas');
    const W=cv.clientWidth,H=cv.clientHeight;
    if(!W||!H) return;
    if(cv.width!==W||cv.height!==H){cv.width=W;cv.height=H;}
    const c=cv.getContext('2d'); c.fillStyle='#181825';c.fillRect(0,0,W,H); navView=null;
    if(!liveMap||!liveImage||performance.now()-liveLast>5000){
      document.getElementById('liveInfo').textContent='Chờ bản đồ mới';
      c.fillStyle='#a6adc8';c.font='14px sans-serif';c.fillText('Chờ bản đồ /map...',20,30);navButtons();return;
    }
    const m=liveMap,scene=liveScene||{},r=m.resolution;
    const scale=Math.min((W-24)/m.width,(H-24)/m.height)*liveZoom;
    const co=Math.cos(m.yaw),si=Math.sin(m.yaw);
    function cell(p){const dx=p.x-m.x,dy=p.y-m.y;return [(co*dx+si*dy)/r,m.height-(-si*dx+co*dy)/r];}
    let ox=(W-m.width*scale)/2,oy=(H-m.height*scale)/2;
    if(document.getElementById('liveFollow').checked&&scene.robot){const p=cell(scene.robot);ox=W/2-p[0]*scale;oy=H/2-p[1]*scale;}
    navView={ox,oy,scale,rev:m.rev};
    function pt(p){const a=cell(p);return [ox+a[0]*scale,oy+a[1]*scale];}
    c.imageSmoothingEnabled=false;c.drawImage(liveImage,ox,oy,m.width*scale,m.height*scale);
    if(document.getElementById('livePath').checked&&scene.path&&scene.path.length){
      c.strokeStyle='#16a34a';c.lineWidth=2.5;c.beginPath();scene.path.forEach((p,i)=>{const a=pt(p);if(i)c.lineTo(...a);else c.moveTo(...a);});c.stroke();
    }
    if(document.getElementById('liveScan').checked&&scene.scan){c.fillStyle='#ef4444';scene.scan.forEach(p=>{const a=pt(p);c.fillRect(a[0]-1.5,a[1]-1.5,3,3);});}
    if(document.getElementById('liveRobot').checked&&scene.robot){
      const p=pt(scene.robot);c.save();c.translate(...p);c.rotate(-(scene.robot.yaw-m.yaw));
      c.fillStyle='#2563eb';c.strokeStyle='white';c.lineWidth=1.5;c.beginPath();c.moveTo(11,0);c.lineTo(-8,-7);c.lineTo(-5,0);c.lineTo(-8,7);c.closePath();c.fill();c.stroke();c.restore();
    }
    if(amclCandidate){
      const p=pt(amclCandidate);c.save();c.translate(...p);c.rotate(-(amclCandidate.yaw-m.yaw));
      c.fillStyle='#cba6f7';c.strokeStyle='#11111b';c.lineWidth=2;c.beginPath();c.moveTo(15,0);c.lineTo(-10,-8);c.lineTo(-10,8);c.closePath();c.fill();c.stroke();c.restore();
    }
    if(navTarget&&navTarget.rev===m.rev){
      const p=pt(navTarget),yaw=Number(document.getElementById('navYaw').value)*Math.PI/180;
      c.save();c.translate(...p);c.rotate(-(yaw-m.yaw));c.strokeStyle='#f9e2af';c.lineWidth=2;c.beginPath();c.arc(0,0,6,0,2*Math.PI);c.moveTo(0,0);c.lineTo(20,0);c.lineTo(14,-5);c.moveTo(20,0);c.lineTo(14,5);c.stroke();c.restore();
    }
    navButtons();
    document.getElementById('liveInfo').textContent=m.width+' × '+m.height+' | '+r.toFixed(3)+' m/cell'+(scene.robot?' | X: '+scene.robot.x.toFixed(2)+' Y: '+scene.robot.y.toFixed(2)+' Yaw: '+(scene.robot.yaw*180/Math.PI).toFixed(1)+'°':' | TF chưa sẵn sàng');
  }
  setInterval(refreshLive, 500);
  window.addEventListener('resize',drawLive);

  refreshTopics();
  setInterval(refreshTopics, 3000);
  setInterval(() => { if (activeTab === 'tab_maps' && !mapBusy) refreshMaps(); }, 3000);
  setInterval(loop, 100);
</script>
</body>
</html>
"""

def quat_to_yaw_deg(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))

def empty_topic_dict():
    return {
        'x': 0.0, 'y': 0.0, 'yaw': 0.0,
        'v': 0.0, 'vy': 0.0, 'w': 0.0,
        'cov_x': 0.0, 'cov_y': 0.0, 'cov_yaw': 0.0, 'cov_vx': 0.0
    }

class WebTelemetryNode(Node):
    def __init__(self):
        super().__init__('web_telemetry_node')
        self.start_time = time.time()
        self.operation_lock = threading.Lock()
        self.map_manager = MapManager(self, self.operation_lock)
        self.control_manager = AGVControlManager(self, self.map_manager, self.operation_lock)
        self.amcl_helper = AMCLHelper(self)
        self.subscribed_topics = {}
        self.subscribed_paths = {}
        self.topic_values = {}
        self.topic_last_time = {}
        self.topic_msg_counts = {}
        self.topic_hz = {}
        self.last_hz_calc = time.time()

        self.integrated_yaw_ref = 0.0
        self.goal_yaw_ref = 0.0
        self.yaw_initialized = False

        for k in ['/cmd_vel', '/odom', '/odometry/filtered', '/imu', '/pose', 'TF:map->base_footprint']:
            self.topic_values[k] = empty_topic_dict()
            self.topic_last_time[k] = 0.0
            self.topic_msg_counts[k] = 0
            self.topic_hz[k] = 0.0

        self.plans = {'/plan': []}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.live_lock = threading.Lock()
        self.live_epoch = 0
        self.live_revision = 0
        self.live_scene_at = 0.0
        self.reset_live_view()
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.live_map_sub = self.create_subscription(OccupancyGrid, '/map', self.live_map_cb, map_qos)
        self.live_scan_sub = self.create_subscription(LaserScan, '/scan', self.live_scan_cb, qos_profile_sensor_data)
        self.create_timer(0.2, self.update_live_scene)
        self.create_timer(0.05, self.update_loop)
        self.create_timer(1.0, self.calc_frequencies)
        self.create_timer(2.0, self.discover_topics)
        self.discover_topics()

    def reset_live_view(self):
        with self.live_lock:
            self.live_epoch += 1
            self.live_map = None
            self.live_scan_msg = None
            self.live_plan = None
            self.live_scene = {}
            self.live_pose_stamp = None
            self.live_pose_at = 0.0

    def live_map_cb(self, msg):
        w, h = int(msg.info.width), int(msg.info.height)
        if msg.header.frame_id != 'map' or not (0 < w <= 4096 and 0 < h <= 4096 and w*h <= 4000000) or len(msg.data) != w*h or not math.isfinite(msg.info.resolution) or msg.info.resolution <= 0:
            with self.live_lock:
                self.live_map = None
            return
        with self.live_lock:
            epoch = self.live_epoch
        origin = msg.info.origin
        cells = base64.b64encode(bytes(v & 255 for v in msg.data)).decode('ascii')
        data = dict(width=w,height=h,resolution=float(msg.info.resolution),x=origin.position.x,y=origin.position.y,yaw=math.radians(quat_to_yaw_deg(origin.orientation)),cells=cells)
        if not all(math.isfinite(data[k]) for k in ('x','y','yaw')):
            return
        with self.live_lock:
            if epoch != self.live_epoch:
                return
            if self.live_map is not None and all(self.live_map[k] == v for k,v in data.items()):
                return
            self.live_revision += 1
            data['rev'] = self.live_revision
            self.live_map = data

    def live_scan_cb(self, msg):
        with self.live_lock:
            self.live_scan_msg = (time.monotonic(),msg)

    def update_live_scene(self):
        now = time.monotonic()
        if not self.get_publishers_info_by_topic('/map'):
            with self.live_lock:
                had_map = self.live_map is not None
            if had_map:
                self.reset_live_view()
            return
        with self.live_lock:
            epoch = self.live_epoch
            scan = self.live_scan_msg
            plan = self.live_plan
            have_map = self.live_map is not None
        if not have_map or self.control_manager.busy:
            return
        robot = None
        try:
            t = self.tf_buffer.lookup_transform('map','base_footprint',rclpy.time.Time())
            stamp = (t.header.stamp.sec,t.header.stamp.nanosec)
            if stamp != self.live_pose_stamp:
                self.live_pose_stamp = stamp
                self.live_pose_at = now
            if now-self.live_pose_at < 1.0:
                robot = dict(x=t.transform.translation.x,y=t.transform.translation.y,yaw=math.radians(quat_to_yaw_deg(t.transform.rotation)))
                if not all(math.isfinite(v) for v in robot.values()): robot = None
        except Exception:
            pass
        points = None
        if scan and now-scan[0] < 0.7 and robot is not None:
            msg = scan[1]
            try:
                if not msg.header.frame_id or (msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0):
                    raise ValueError('Invalid scan timestamp/frame')
                t = self.tf_buffer.lookup_transform('map',msg.header.frame_id,rclpy.time.Time.from_msg(msg.header.stamp))
                q=t.transform.rotation; tr=t.transform.translation
                # Xoay các điểm quét phẳng bằng quaternion đầy đủ của cảm biến, sau đó tịnh tiến.
                xx=1-2*(q.y*q.y+q.z*q.z); xy=2*(q.x*q.y-q.z*q.w)
                yx=2*(q.x*q.y+q.z*q.w); yy=1-2*(q.x*q.x+q.z*q.z)
                points=[]
                step=max(1,math.ceil(len(msg.ranges)/720))
                for i in range(0,len(msg.ranges),step):
                    d=msg.ranges[i]
                    if not math.isfinite(d) or d < msg.range_min or d > msg.range_max: continue
                    a=msg.angle_min+i*msg.angle_increment
                    x=d*math.cos(a); y=d*math.sin(a)
                    px=tr.x+xx*x+xy*y; py=tr.y+yx*x+yy*y
                    if math.isfinite(px) and math.isfinite(py): points.append(dict(x=px,y=py))
            except Exception:
                points=None
        path = plan[1] if plan and now-plan[0]<5.0 and robot is not None else []
        scene=dict(robot=robot,scan=points,path=path)
        with self.live_lock:
            if epoch==self.live_epoch:
                self.live_scene=scene
                self.live_scene_at=now

    def live_payload(self, revision):
        with self.live_lock:
            if self.control_manager.busy or self.live_map is None:
                return dict(ok=False,message='Đang chuyển chế độ hoặc chờ /map mới.')
            m=self.live_map
            scene=self.live_scene if time.monotonic()-self.live_scene_at < 1.5 else {}
            status=('TF: OK' if scene.get('robot') is not None else 'TF: chưa có hoặc quá hạn')
            status+=' | '+('LiDAR: '+str(len(scene['scan']))+' điểm' if scene.get('scan') is not None else 'LiDAR: chưa có TF/dữ liệu mới')
            status+=' | '+('Path gần nhất: '+str(len(scene['path']))+' điểm' if scene.get('path') else 'Chưa có path mới')
            return dict(ok=True,map=None if str(m['rev'])==revision else m,scene=scene,message=status)

    def discover_topics(self):
        for name, types in self.get_topic_names_and_types():
            if not types:
                continue
            msg_type_str = types[0]

            if msg_type_str == 'nav_msgs/msg/Path' and name not in self.subscribed_paths:
                self.plans[name] = []
                self.create_subscription(
                    Path, name,
                    lambda msg, t_name=name: self.plan_cb(msg, t_name),
                    10
                )
                self.subscribed_paths[name] = msg_type_str
                continue

            if name in self.subscribed_topics:
                continue

            if msg_type_str in TYPE_MAP:
                msg_cls = TYPE_MAP[msg_type_str]
                if name not in self.topic_values:
                    self.topic_values[name] = empty_topic_dict()
                    self.topic_last_time[name] = 0.0
                    self.topic_msg_counts[name] = 0
                    self.topic_hz[name] = 0.0
                self.create_subscription(
                    msg_cls, name,
                    lambda msg, t_name=name, t_str=msg_type_str: self.generic_cb(msg, t_name, t_str),
                    qos_profile_sensor_data
                )
                self.subscribed_topics[name] = msg_type_str

    def generic_cb(self, msg, name, type_str):
        now = time.time()
        self.topic_last_time[name] = now
        self.topic_msg_counts[name] = self.topic_msg_counts.get(name, 0) + 1
        d = self.topic_values[name]

        if type_str == 'nav_msgs/msg/Odometry':
            d['x'] = msg.pose.pose.position.x
            d['y'] = msg.pose.pose.position.y
            d['yaw'] = quat_to_yaw_deg(msg.pose.pose.orientation)
            d['v'] = msg.twist.twist.linear.x
            d['vy'] = msg.twist.twist.linear.y
            d['w'] = msg.twist.twist.angular.z
            d['cov_x'] = float(msg.pose.covariance[0])
            d['cov_y'] = float(msg.pose.covariance[7])
            d['cov_yaw'] = float(msg.pose.covariance[35])
            d['cov_vx'] = float(msg.twist.covariance[0])
            if name == '/odom' and not self.yaw_initialized:
                self.integrated_yaw_ref = d['yaw']
                self.yaw_initialized = True

        elif type_str == 'geometry_msgs/msg/Twist':
            d['v'] = msg.linear.x
            d['vy'] = msg.linear.y
            d['w'] = msg.angular.z

        elif type_str == 'sensor_msgs/msg/Imu':
            d['yaw'] = quat_to_yaw_deg(msg.orientation)
            d['w'] = msg.angular_velocity.z

        elif type_str == 'geometry_msgs/msg/PoseStamped':
            d['x'] = msg.pose.position.x
            d['y'] = msg.pose.position.y
            d['yaw'] = quat_to_yaw_deg(msg.pose.orientation)
            if name == '/goal_pose':
                ox = self.topic_values['/odom']['x']
                oy = self.topic_values['/odom']['y']
                self.goal_yaw_ref = math.degrees(math.atan2(d['y'] - oy, d['x'] - ox))

        elif type_str == 'geometry_msgs/msg/PoseWithCovarianceStamped':
            d['x'] = msg.pose.pose.position.x
            d['y'] = msg.pose.pose.position.y
            d['yaw'] = quat_to_yaw_deg(msg.pose.pose.orientation)
            d['cov_x'] = float(msg.pose.covariance[0])
            d['cov_y'] = float(msg.pose.covariance[7])
            d['cov_yaw'] = float(msg.pose.covariance[35])

    def plan_cb(self, msg, topic_name='/plan'):
        if topic_name == '/plan' and msg.header.frame_id == 'map':
            with self.live_lock:
                step_live = max(1, math.ceil(len(msg.poses)/2000))
                path = [{'x': p.pose.position.x, 'y': p.pose.position.y} for p in msg.poses[::step_live] if math.isfinite(p.pose.position.x) and math.isfinite(p.pose.position.y)]
                self.live_plan = (time.monotonic(), path)
        step = max(1, len(msg.poses) // 60)
        self.plans[topic_name] = [{'x': p.pose.position.x, 'y': p.pose.position.y} for p in msg.poses[::step]]
        if len(msg.poses) > 3:
            ox = self.topic_values['/odom']['x']
            oy = self.topic_values['/odom']['y']
            idx = min(5, len(msg.poses) - 1)
            tx = msg.poses[idx].pose.position.x
            ty = msg.poses[idx].pose.position.y
            self.goal_yaw_ref = math.degrees(math.atan2(ty - oy, tx - ox))

    def update_loop(self):
        now = time.time()
        dt = 0.05
        w_ref = self.topic_values['/cmd_vel']['w']
        if abs(w_ref) > 1e-4:
            self.integrated_yaw_ref += math.degrees(w_ref * dt)
            while self.integrated_yaw_ref > 180.0:
                self.integrated_yaw_ref -= 360.0
            while self.integrated_yaw_ref < -180.0:
                self.integrated_yaw_ref += 360.0

        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            d = self.topic_values['TF:map->base_footprint']
            d['x'] = t.transform.translation.x
            d['y'] = t.transform.translation.y
            d['yaw'] = quat_to_yaw_deg(t.transform.rotation)
            self.topic_last_time['TF:map->base_footprint'] = now
            self.topic_msg_counts['TF:map->base_footprint'] = self.topic_msg_counts.get('TF:map->base_footprint', 0) + 1
        except Exception:
            pass

    def calc_frequencies(self):
        now = time.time()
        dt = max(0.1, now - self.last_hz_calc)
        for name, cnt in list(self.topic_msg_counts.items()):
            if now - self.topic_last_time.get(name, 0.0) > 1.5:
                self.topic_hz[name] = 0.0
            else:
                self.topic_hz[name] = cnt / dt
            self.topic_msg_counts[name] = 0
        self.last_hz_calc = now

    def is_model_connected(self):
        now = time.time()
        odom_alive = (now - self.topic_last_time.get('/odom', 0.0)) < 1.5
        imu_alive  = (now - self.topic_last_time.get('/imu', 0.0)) < 1.5
        return odom_alive or imu_alive

    def get_available_topics(self):
        res = []
        for k, v in sorted(self.subscribed_topics.items()):
            res.append({'name': k, 'type': v, 'hz': self.topic_hz.get(k, 0.0)})
        res.append({
            'name': 'TF:map->base_footprint',
            'type': 'tf2_msgs/Transform',
            'hz': self.topic_hz.get('TF:map->base_footprint', 0.0)
        })

        path_res = []
        all_paths = set(list(self.subscribed_paths.keys()) + ['/plan'])
        for pk in sorted(all_paths):
            pts_cnt = len(self.plans.get(pk, []))
            path_res.append({'name': pk, 'pts': pts_cnt})

        return {'topics': res, 'path_topics': path_res}

ros_node = None

class DashboardHandler(BaseHTTPRequestHandler):
    def _send_bytes(self, content_type, data_bytes, status=200):
        try:
            self.send_response(status)
            self.send_header('Content-type', content_type)
            self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate')
            self.end_headers()
            self.wfile.write(data_bytes)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _send_json(self, payload, status=200):
        self._send_bytes('application/json; charset=utf-8', json.dumps(payload, ensure_ascii=False).encode('utf-8'), status)

    def do_POST(self):
        if self.path not in ('/api/map/save', '/api/mode', '/api/nav/goal', '/api/nav/initialpose', '/api/nav/cancel', '/api/manual/start', '/api/manual/command', '/api/manual/stop', '/api/amcl/search', '/api/amcl/apply', '/api/amcl/export'):
            self._send_json({'ok': False, 'message': 'API không tồn tại.'}, 404)
            return
        # Chặn yêu cầu khác nguồn từ trình duyệt. Đây không phải cơ chế xác thực.
        origin = self.headers.get('Origin')
        if origin != 'http://' + self.headers.get('Host', ''):
            self._send_json({'ok': False, 'message': 'Yêu cầu không cùng nguồn.'}, 403)
            return
        if self.headers.get_content_type() != 'application/json':
            self._send_json({'ok': False, 'message': 'Yêu cầu JSON.'}, 415)
            return
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size <= 4096:
                raise ValueError('Kích thước yêu cầu không hợp lệ.')
            body = json.loads(self.rfile.read(size))
            if not isinstance(body, dict):
                raise ValueError('Dữ liệu không hợp lệ.')
            if self.path.startswith(('/api/nav/', '/api/manual/', '/api/amcl/')):
                if self.client_address[0] != '127.0.0.1' or self.headers.get('Host') not in ('localhost:8080','127.0.0.1:8080'):
                    self._send_json({'ok':False,'message':'Điều khiển V6 chỉ cho phép localhost.'},403)
                    return
                if self.path == '/api/amcl/search':
                    self._send_json(ros_node.amcl_helper.search())
                elif self.path == '/api/amcl/apply':
                    self._send_json(ros_node.amcl_helper.apply(body))
                elif self.path == '/api/amcl/export':
                    if body.get('confirmed') is not True:
                        raise ValueError('Cần xác nhận bản đồ và vị trí đang đúng.')
                    self._send_json(ros_node.amcl_helper.save_reference())
                elif self.path == '/api/manual/start':
                    self._send_json(ros_node.control_manager.manual_start())
                elif self.path == '/api/manual/command':
                    self._send_json(ros_node.control_manager.manual_command(body))
                elif self.path == '/api/manual/stop':
                    self._send_json(ros_node.control_manager.manual_stop(body))
                elif self.path == '/api/nav/cancel':
                    self._send_json(ros_node.control_manager.cancel_nav())
                else:
                    self._send_json(ros_node.control_manager.send_nav(body, initial=self.path == '/api/nav/initialpose'))
            elif self.path == '/api/map/save':
                self._send_json(ros_node.map_manager.save_pose_graph(body.get('name')))
            else:
                self._send_json(ros_node.control_manager.switch_mode(body.get('mode'), body.get('name')))
        except ValueError as e:
            self._send_json({'ok': False, 'message': str(e)}, 400)
        except TimeoutError as e:
            self._send_json({'ok': False, 'message': str(e)}, 504)
        except RuntimeError as e:
            self._send_json({'ok': False, 'message': str(e)}, 409)
        except Exception as e:
            ros_node.get_logger().error(f'Map/mode error: {e}')
            self._send_json({'ok': False, 'message': 'Lỗi xử lý map/chế độ trên máy ROS2.'}, 500)

    def do_GET(self):
        parsed = urlsplit(self.path)
        if parsed.path == '/api/live-map':
            rev = parse_qs(parsed.query).get('rev', ['-1'])[0]
            self._send_json(ros_node.live_payload(rev))
        elif parsed.path == '/api/manual/status':
            self._send_json(ros_node.control_manager.manual_status())
        elif parsed.path == '/api/nav/status':
            self._send_json(ros_node.control_manager.nav_status())
        elif self.path == '/api/maps':
            try:
                payload = ros_node.map_manager.list_saved_maps()
                payload['manager'] = ros_node.control_manager.status()
                self._send_json(payload)
            except Exception as e:
                ros_node.get_logger().error(f'Map list error: {e}')
                self._send_json({'ok': False, 'message': 'Không đọc được thư mục maps.'}, 500)
        elif self.path == '/api/data':
            now = time.time()
            payload = {
                'time': now - ros_node.start_time,
                'model_connected': ros_node.is_model_connected(),
                'hz': {
                    'odom': ros_node.topic_hz.get('/odom', 0.0),
                    'imu': ros_node.topic_hz.get('/imu', 0.0),
                    'ekf': ros_node.topic_hz.get('/odometry/filtered', 0.0),
                },
                'integrated_yaw_ref': ros_node.integrated_yaw_ref,
                'goal_yaw_ref': ros_node.goal_yaw_ref,
                'topics': ros_node.topic_values,
                'plans': ros_node.plans
            }
            self._send_bytes('application/json', json.dumps(payload).encode('utf-8'))
        elif self.path == '/api/topics':
            self._send_bytes('application/json', json.dumps(ros_node.get_available_topics()).encode('utf-8'))
        elif self.path == '/api/sync_yaw':
            ros_node.integrated_yaw_ref = ros_node.topic_values['/odom']['yaw']
            self._send_bytes('text/plain', b'OK')
        else:
            self._send_bytes('text/html; charset=utf-8', HTML_PAGE.encode('utf-8'))

    def log_message(self, format, *args):
        return

def main():
    global ros_node
    rclpy.init()
    ros_node = WebTelemetryNode()

    server = ThreadingHTTPServer((os.environ.get('AGV_DASHBOARD_BIND', '127.0.0.1'), 8080), DashboardHandler)
    server.daemon_threads = True
    server_thread = threading.Thread(target=server.serve_forever, daemon=True)
    server_thread.start()

    print("=====================================================")
    print(" Web Dashboard (PID, EKF & SLAM/A*): http://localhost:8080")
    print(" Nhấn Ctrl+C để dừng.")
    print("=====================================================")

    try:
        rclpy.spin(ros_node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        ros_node.amcl_helper.close()
        ros_node.control_manager.close()
        ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()