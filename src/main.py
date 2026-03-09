"""
Robot Backend Service - Main Application
FastAPI server for SO100 robot control and camera streaming
"""
from fastapi import FastAPI
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import HTMLResponse
from contextlib import asynccontextmanager
import logging
from pathlib import Path

from .config import settings
from .modules import RobotController, CameraManager
from .api import robot, camera, websocket
from .utils import setup_logger

# Setup logging
logger = setup_logger("main", log_dir="logs")


# Global instances
robot_ctrl: RobotController = None
camera_mgr: CameraManager = None


@asynccontextmanager
async def lifespan(app: FastAPI):
    """Startup and shutdown events"""
    global robot_ctrl, camera_mgr
    
    # Startup
    logger.info("=" * 60)
    logger.info("Robot Backend Service Starting")
    logger.info("=" * 60)
    urdf_path = Path(settings.robot_urdf).expanduser()
    logger.info(
        "Runtime robot config: urdf=%s (exists=%s), end_effector_frame=%s, ik_tolerance=%.6f",
        str(urdf_path),
        urdf_path.exists(),
        settings.robot_end_effector_frame,
        settings.ik_position_tolerance,
    )
    
    # Initialize robot controller
    logger.info("Initializing robot controller...")
    robot_ctrl = RobotController(
        port=settings.robot_port,
        lerobot_repo_path=settings.lerobot_repo_path,
        urdf_path=settings.robot_urdf,
        calibration_dir=settings.calibration_dir,
        safe_position_file=settings.safe_position_file,
        end_effector_frame=settings.robot_end_effector_frame,
        ik_position_weight=settings.ik_position_weight,
        ik_position_tolerance=settings.ik_position_tolerance,
    )
    
    # Connect to robot
    if robot_ctrl.connect():
        logger.info("✅ Robot connected")
    else:
        logger.warning("⚠️  Robot connection failed (will retry on API calls)")
    
    # Initialize camera manager
    logger.info("Initializing camera manager...")
    camera_mgr = CameraManager(
        usb_camera_id=settings.usb_camera_id,
        fps=settings.camera_fps,
        jpeg_quality=settings.stream_quality
    )
    
    # Start cameras
    if camera_mgr.start():
        logger.info("✅ Cameras started")
    else:
        logger.warning("⚠️  Camera startup failed")
    
    # Inject controllers into API modules
    robot.set_robot_controller(robot_ctrl)
    camera.set_camera_manager(camera_mgr)
    websocket.set_controllers(robot_ctrl, camera_mgr)
    
    logger.info("=" * 60)
    logger.info(f"Server ready at http://{settings.host}:{settings.port}")
    logger.info(f"API docs at http://{settings.host}:{settings.port}/docs")
    logger.info("=" * 60)
    
    yield
    
    # Shutdown
    logger.info("Shutting down...")
    
    if camera_mgr:
        camera_mgr.stop()
        logger.info("Cameras stopped")
    
    if robot_ctrl:
        robot_ctrl.disconnect()
        logger.info("Robot disconnected")
    
    logger.info("Shutdown complete")


# Create FastAPI app
app = FastAPI(
    title="Robot Backend Service",
    description="REST + WebSocket API for SO100 robot control and camera streaming",
    version="1.0.0",
    lifespan=lifespan
)

# CORS middleware
app.add_middleware(
    CORSMiddleware,
    allow_origins=settings.cors_origins,
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# Include routers
app.include_router(robot.router)
app.include_router(camera.router)
app.include_router(websocket.router)


# Root endpoint
@app.get("/", response_class=HTMLResponse)
async def root():
    """Root endpoint with service info"""
    html_content = """
    <!DOCTYPE html>
    <html>
    <head>
        <title>Robot Backend Service</title>
        <style>
            body {
                font-family: Arial, sans-serif;
                max-width: 800px;
                margin: 50px auto;
                padding: 20px;
                background: #f5f5f5;
            }
            .container {
                background: white;
                padding: 30px;
                border-radius: 10px;
                box-shadow: 0 2px 10px rgba(0,0,0,0.1);
            }
            h1 { color: #333; }
            h2 { color: #666; margin-top: 30px; }
            .endpoint {
                background: #f9f9f9;
                padding: 10px;
                margin: 10px 0;
                border-left: 4px solid #4CAF50;
                font-family: monospace;
            }
            .method {
                display: inline-block;
                padding: 2px 8px;
                border-radius: 3px;
                font-weight: bold;
                margin-right: 10px;
            }
            .get { background: #61affe; color: white; }
            .post { background: #49cc90; color: white; }
            .ws { background: #fca130; color: white; }
            a { color: #4CAF50; text-decoration: none; }
            a:hover { text-decoration: underline; }
        </style>
    </head>
    <body>
        <div class="container">
            <h1>🤖 Robot Backend Service</h1>
            <p>REST + WebSocket API for SO100 robot control and camera streaming</p>
            
            <h2>📚 Documentation</h2>
            <p><a href="/docs" target="_blank">Interactive API Documentation (Swagger UI)</a></p>
            <p><a href="/redoc" target="_blank">Alternative Documentation (ReDoc)</a></p>
            <p><a href="/viewer" target="_blank">Camera Viewer</a></p>
            
            <h2>🔌 API Endpoints</h2>
            
            <h3>Robot Control</h3>
            <div class="endpoint">
                <span class="method get">GET</span> /api/robot/status
            </div>
            <div class="endpoint">
                <span class="method get">GET</span> /api/robot/position
            </div>
            <div class="endpoint">
                <span class="method post">POST</span> /api/robot/move/joint
            </div>
            <div class="endpoint">
                <span class="method post">POST</span> /api/robot/move/joints
            </div>
            <div class="endpoint">
                <span class="method post">POST</span> /api/robot/move/xyz
            </div>
            <div class="endpoint">
                <span class="method post">POST</span> /api/robot/move/relative
            </div>
            
            <h3>Camera</h3>
            <div class="endpoint">
                <span class="method get">GET</span> /api/camera/list
            </div>
            <div class="endpoint">
                <span class="method get">GET</span> /api/camera/status
            </div>
            <div class="endpoint">
                <span class="method get">GET</span> /api/camera/snapshot/{camera_id}
            </div>
            
            <h3>WebSocket Streaming</h3>
            <div class="endpoint">
                <span class="method ws">WS</span> /ws/robot/state
            </div>
            <div class="endpoint">
                <span class="method ws">WS</span> /ws/camera/{camera_id}
            </div>
            
            <h2>💡 Quick Examples</h2>
            <pre style="background: #f9f9f9; padding: 15px; border-radius: 5px; overflow-x: auto;">
# Get robot status
curl /api/robot/status

# Move to XYZ position
curl -X POST /api/robot/move/xyz \\
  -H "Content-Type: application/json" \\
  -d '{"x": 0.2, "y": 0.0, "z": 0.15}'

# Get camera snapshot
curl /api/camera/snapshot/usb -o snapshot.jpg
            </pre>
        </div>
    </body>
    </html>
    """
    return HTMLResponse(content=html_content)


@app.get("/viewer", response_class=HTMLResponse)
async def camera_viewer():
    """Simple web viewer for live camera preview and XYZ control."""
    html_content = """
    <!DOCTYPE html>
    <html>
    <head>
        <title>Robot Camera Viewer</title>
        <style>
            body {
                font-family: Arial, sans-serif;
                margin: 0;
                padding: 24px;
                background: #111827;
                color: #f3f4f6;
            }
            .container {
                max-width: 1400px;
                margin: 0 auto;
            }
            h1 {
                margin-top: 0;
                margin-bottom: 8px;
            }
            .subtitle {
                color: #9ca3af;
                margin-bottom: 24px;
            }
            .toolbar {
                display: flex;
                gap: 12px;
                align-items: center;
                flex-wrap: wrap;
                margin-bottom: 20px;
                padding: 16px;
                background: #1f2937;
                border-radius: 12px;
            }
            label {
                font-weight: bold;
            }
            select, button {
                font: inherit;
                padding: 10px 12px;
                border-radius: 8px;
                border: 1px solid #374151;
                background: #111827;
                color: #f3f4f6;
            }
            button {
                cursor: pointer;
            }
            button.primary {
                background: #2563eb;
                border-color: #2563eb;
            }
            button.primary:hover {
                background: #1d4ed8;
            }
            button:hover {
                background: #1f2937;
            }
            .status {
                margin-left: auto;
                color: #d1d5db;
            }
            .layout {
                display: flex;
                flex-direction: column;
                gap: 20px;
            }
            .video-grid {
                display: grid;
                grid-template-columns: repeat(auto-fit, minmax(280px, 1fr));
                gap: 20px;
            }
            .panel {
                background: #1f2937;
                border-radius: 12px;
                padding: 16px;
                box-shadow: 0 8px 30px rgba(0, 0, 0, 0.25);
            }
            .panel.hidden {
                display: none;
            }
            .panel h2 {
                margin-top: 0;
                margin-bottom: 8px;
                font-size: 18px;
            }
            .meta {
                font-size: 13px;
                color: #9ca3af;
                margin-bottom: 12px;
                min-height: 18px;
            }
            .stack {
                display: flex;
                flex-direction: column;
                gap: 20px;
                min-width: 0;
            }
            .viewer-frame {
                width: 100%;
                aspect-ratio: 4 / 3;
                object-fit: contain;
                background: #000;
                border-radius: 10px;
                border: 1px solid #374151;
            }
            .empty {
                padding: 24px;
                background: #1f2937;
                border-radius: 12px;
                color: #d1d5db;
            }
            .form-grid {
                display: grid;
                grid-template-columns: repeat(2, minmax(0, 1fr));
                gap: 12px;
            }
            .field {
                display: flex;
                flex-direction: column;
                gap: 6px;
            }
            .field label {
                font-size: 14px;
                color: #d1d5db;
            }
            .field input {
                font: inherit;
                padding: 10px 12px;
                border-radius: 8px;
                border: 1px solid #374151;
                background: #111827;
                color: #f3f4f6;
            }
            .field.full {
                grid-column: 1 / -1;
            }
            .button-row {
                display: flex;
                gap: 12px;
                flex-wrap: wrap;
                margin-top: 16px;
            }
            .checkbox-row {
                display: flex;
                align-items: center;
                gap: 8px;
                margin-top: 12px;
                color: #d1d5db;
            }
            .checkbox-row input {
                margin: 0;
            }
            .pose-readout {
                font-size: 13px;
                line-height: 1.6;
                color: #d1d5db;
                background: #111827;
                border: 1px solid #374151;
                border-radius: 10px;
                padding: 12px;
                margin-top: 12px;
                white-space: pre-wrap;
            }
            .command-status {
                margin-top: 12px;
                font-size: 14px;
                min-height: 20px;
                color: #d1d5db;
            }
            .command-status.error {
                color: #fca5a5;
            }
            .command-status.success {
                color: #86efac;
            }
            .hint {
                margin-top: 18px;
                color: #9ca3af;
                font-size: 14px;
            }
            @media (max-width: 860px) {
                body {
                    padding: 16px;
                }
                .toolbar,
                .panel,
                .empty {
                    padding: 14px;
                }
                .status {
                    width: 100%;
                    margin-left: 0;
                }
                .form-grid {
                    grid-template-columns: 1fr;
                }
            }
        </style>
    </head>
    <body>
        <div class="container">
            <h1>Robot Camera Viewer</h1>
            <div class="subtitle">Select a camera source for live preview, and send `move/xyz` commands while monitoring the live video.</div>

            <div class="toolbar">
                <label for="camera-select">Camera Source</label>
                <select id="camera-select" disabled>
                    <option>Loading cameras...</option>
                </select>
                <button id="refresh-btn" type="button">Refresh Camera List</button>
                <button id="torque-enable-btn" class="primary" type="button">使能</button>
                <button id="torque-disable-btn" type="button">失能</button>
                <div class="status" id="status">Initializing...</div>
            </div>

            <div id="empty-state" class="empty">
                Waiting for camera list...
            </div>

            <div class="layout">
                <div class="stack">
                    <div class="video-grid">
                        <div id="rgb-panel" class="panel hidden">
                            <h2 id="rgb-title">RGB</h2>
                            <div id="rgb-meta" class="meta"></div>
                            <img id="rgb-image" class="viewer-frame" alt="RGB camera stream" />
                        </div>

                        <div id="depth-panel" class="panel hidden">
                            <h2 id="depth-title">Depth</h2>
                            <div id="depth-meta" class="meta"></div>
                            <img id="depth-image" class="viewer-frame" alt="Depth camera stream" />
                        </div>
                    </div>
                </div>

                <div class="stack">
                    <div class="panel">
                        <h2>Move XYZ</h2>
                        <div class="meta">Only XYZ is controlled, matching lerobot's EE control demo for 5-axis SO100.</div>

                        <form id="pose-form">
                            <div class="form-grid">
                                <div class="field">
                                    <label for="pose-x">X (m)</label>
                                    <input id="pose-x" name="x" type="number" step="0.001" required />
                                </div>
                                <div class="field">
                                    <label for="pose-y">Y (m)</label>
                                    <input id="pose-y" name="y" type="number" step="0.001" required />
                                </div>
                                <div class="field">
                                    <label for="pose-z">Z (m)</label>
                                    <input id="pose-z" name="z" type="number" step="0.001" required />
                                </div>
                                <div class="field">
                                    <label for="pose-gripper">Gripper (0-100, optional)</label>
                                    <input id="pose-gripper" name="gripper" type="number" step="1" min="0" max="100" />
                                </div>
                            </div>

                            <div class="button-row">
                                <button id="sync-pose-btn" type="button">同步当前 XYZ</button>
                                <button id="send-pose-btn" class="primary" type="submit">发送 Move XYZ</button>
                            </div>

                            <label class="checkbox-row" for="auto-sync-toggle">
                                <input id="auto-sync-toggle" type="checkbox" />
                                <span>自动把当前 XYZ 同步到输入框</span>
                            </label>
                        </form>

                        <div id="command-status" class="command-status"></div>
                    </div>

                    <div class="panel">
                        <h2>Move Joint</h2>
                        <div class="meta">Joint values use degrees. `gripper` is synchronized and submitted as an integer. Safe restore also uses joint-angle control.</div>

                        <form id="joint-form">
                            <div class="form-grid">
                                <div class="field">
                                    <label for="joint-shoulder-pan">shoulder_pan (deg)</label>
                                    <input id="joint-shoulder-pan" name="shoulder_pan" type="number" step="0.01" />
                                </div>
                                <div class="field">
                                    <label for="joint-shoulder-lift">shoulder_lift (deg)</label>
                                    <input id="joint-shoulder-lift" name="shoulder_lift" type="number" step="0.01" />
                                </div>
                                <div class="field">
                                    <label for="joint-elbow-flex">elbow_flex (deg)</label>
                                    <input id="joint-elbow-flex" name="elbow_flex" type="number" step="0.01" />
                                </div>
                                <div class="field">
                                    <label for="joint-wrist-flex">wrist_flex (deg)</label>
                                    <input id="joint-wrist-flex" name="wrist_flex" type="number" step="0.01" />
                                </div>
                                <div class="field">
                                    <label for="joint-wrist-roll">wrist_roll (deg)</label>
                                    <input id="joint-wrist-roll" name="wrist_roll" type="number" step="0.01" />
                                </div>
                                <div class="field">
                                    <label for="joint-gripper">gripper</label>
                                    <input id="joint-gripper" name="gripper" type="number" step="1" min="0" max="100" />
                                </div>
                            </div>

                            <div class="button-row">
                                <button id="sync-joint-btn" type="button">同步当前关节角</button>
                                <button id="send-joint-btn" class="primary" type="submit">发送 Move Joint</button>
                                <button id="restore-safe-btn" type="button">一键恢复安全位置</button>
                            </div>

                            <label class="checkbox-row" for="auto-sync-joint-toggle">
                                <input id="auto-sync-joint-toggle" type="checkbox" />
                                <span>自动把当前关节角同步到输入框</span>
                            </label>
                        </form>

                        <div id="joint-command-status" class="command-status"></div>
                    </div>

                    <div class="panel">
                        <h2>Current Robot Pose</h2>
                        <div id="robot-meta" class="meta">Connecting robot state stream...</div>
                        <div id="pose-readout" class="pose-readout">Waiting for robot state...</div>
                    </div>

                    <div class="panel">
                        <h2>Current Robot Joints</h2>
                        <div id="joint-meta" class="meta">Connecting robot state stream...</div>
                        <div id="joint-readout" class="pose-readout">Waiting for joint state...</div>
                    </div>
                </div>
            </div>

            <div class="hint">
                Video streams are rendered from camera WebSockets. Robot state uses `/ws/robot/state`, and commands are sent to `POST /api/robot/move/xyz` and `POST /api/robot/move/joint`.
            </div>
        </div>

        <script>
            const state = {
                sources: [],
                cameraSockets: {},
                robotSocket: null,
                lastRobotPose: null
            };
            const jointNames = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"];

            const selectEl = document.getElementById("camera-select");
            const statusEl = document.getElementById("status");
            const emptyStateEl = document.getElementById("empty-state");
            const refreshBtn = document.getElementById("refresh-btn");
            const torqueEnableBtn = document.getElementById("torque-enable-btn");
            const torqueDisableBtn = document.getElementById("torque-disable-btn");

            const rgbPanel = document.getElementById("rgb-panel");
            const depthPanel = document.getElementById("depth-panel");
            const rgbTitle = document.getElementById("rgb-title");
            const depthTitle = document.getElementById("depth-title");
            const rgbMeta = document.getElementById("rgb-meta");
            const depthMeta = document.getElementById("depth-meta");
            const rgbImage = document.getElementById("rgb-image");
            const depthImage = document.getElementById("depth-image");
            const poseForm = document.getElementById("pose-form");
            const syncPoseBtn = document.getElementById("sync-pose-btn");
            const sendPoseBtn = document.getElementById("send-pose-btn");
            const autoSyncToggle = document.getElementById("auto-sync-toggle");
            const jointForm = document.getElementById("joint-form");
            const syncJointBtn = document.getElementById("sync-joint-btn");
            const sendJointBtn = document.getElementById("send-joint-btn");
            const restoreSafeBtn = document.getElementById("restore-safe-btn");
            const autoSyncJointToggle = document.getElementById("auto-sync-joint-toggle");
            const robotMeta = document.getElementById("robot-meta");
            const poseReadout = document.getElementById("pose-readout");
            const jointMeta = document.getElementById("joint-meta");
            const jointReadout = document.getElementById("joint-readout");
            const commandStatus = document.getElementById("command-status");
            const jointCommandStatus = document.getElementById("joint-command-status");
            const poseInputs = {
                x: document.getElementById("pose-x"),
                y: document.getElementById("pose-y"),
                z: document.getElementById("pose-z"),
                gripper: document.getElementById("pose-gripper")
            };
            const jointInputs = {
                shoulder_pan: document.getElementById("joint-shoulder-pan"),
                shoulder_lift: document.getElementById("joint-shoulder-lift"),
                elbow_flex: document.getElementById("joint-elbow-flex"),
                wrist_flex: document.getElementById("joint-wrist-flex"),
                wrist_roll: document.getElementById("joint-wrist-roll"),
                gripper: document.getElementById("joint-gripper")
            };

            function setStatus(message) {
                statusEl.textContent = message;
            }

            function setCommandStatus(message, level = "") {
                commandStatus.textContent = message;
                commandStatus.className = "command-status";
                if (level) {
                    commandStatus.classList.add(level);
                }
            }

            function setJointCommandStatus(message, level = "") {
                jointCommandStatus.textContent = message;
                jointCommandStatus.className = "command-status";
                if (level) {
                    jointCommandStatus.classList.add(level);
                }
            }

            function getErrorDetailMessage(detail) {
                if (!detail) {
                    return "";
                }
                if (typeof detail === "string") {
                    return detail;
                }
                if (typeof detail === "object" && typeof detail.message === "string") {
                    return detail.message;
                }
                try {
                    return JSON.stringify(detail);
                } catch (error) {
                    return String(detail);
                }
            }

            function formatKinematicsReason(position) {
                if (!position) {
                    return "";
                }
                if (typeof position.pose_unavailable_reason === "string" && position.pose_unavailable_reason) {
                    return position.pose_unavailable_reason;
                }
                if (position.kinematics_available === false) {
                    return "Kinematics unavailable";
                }
                return "";
            }

            function formatNumber(value, digits = 3) {
                if (typeof value !== "number" || Number.isNaN(value)) {
                    return "-";
                }
                return value.toFixed(digits);
            }

            function formatInputNumber(value, digits = 3) {
                if (typeof value !== "number" || Number.isNaN(value)) {
                    return "";
                }
                return value.toFixed(digits);
            }

            function formatGripperInteger(value) {
                if (typeof value !== "number" || Number.isNaN(value)) {
                    return "";
                }
                return String(Math.round(value));
            }

            function formatJointInputValue(jointName, value) {
                if (jointName === "gripper") {
                    return formatGripperInteger(value);
                }
                return formatInputNumber(value, 2);
            }

            function formatJointDisplayValue(jointName, value) {
                if (typeof value !== "number" || Number.isNaN(value)) {
                    return "-";
                }
                if (jointName === "gripper") {
                    return String(Math.round(value));
                }
                return value.toFixed(2);
            }

            function closeCameraSockets() {
                Object.values(state.cameraSockets).forEach((socket) => {
                    if (socket && socket.readyState < WebSocket.CLOSING) {
                        socket.close();
                    }
                });
                state.cameraSockets = {};
            }

            function closeRobotSocket() {
                if (state.robotSocket && state.robotSocket.readyState < WebSocket.CLOSING) {
                    state.robotSocket.close();
                }
                state.robotSocket = null;
            }

            function updatePoseInputs(position) {
                if (!position || !position.xyz || !position.rpy) {
                    return;
                }

                poseInputs.x.value = formatInputNumber(position.xyz[0]);
                poseInputs.y.value = formatInputNumber(position.xyz[1]);
                poseInputs.z.value = formatInputNumber(position.xyz[2]);

                const gripper = position.joints && typeof position.joints.gripper === "number"
                    ? position.joints.gripper
                    : "";
                poseInputs.gripper.value = gripper === "" ? "" : formatGripperInteger(gripper);
            }

            function updateJointInputs(position) {
                const joints = position && position.joints ? position.joints : null;
                if (!joints) {
                    return;
                }

                for (const jointName of jointNames) {
                    const value = joints[jointName];
                    jointInputs[jointName].value = typeof value === "number"
                        ? formatJointInputValue(jointName, value)
                        : "";
                }
            }

            function renderRobotPose(position) {
                if (!position) {
                    poseReadout.textContent = "Robot pose unavailable";
                    return;
                }

                if (!position.xyz || !position.rpy) {
                    const reason = formatKinematicsReason(position);
                    poseReadout.textContent = reason
                        ? `Robot pose unavailable\nreason = ${reason}`
                        : "Robot pose unavailable";
                    return;
                }

                const xyz = position.xyz || [];
                const rpy = position.rpy || [];
                const gripper = position.joints && typeof position.joints.gripper === "number"
                    ? formatJointDisplayValue("gripper", position.joints.gripper)
                    : "-";
                const timeText = position.timestamp
                    ? new Date(position.timestamp * 1000).toLocaleTimeString()
                    : "-";

                poseReadout.textContent =
`xyz  = [${formatNumber(xyz[0])}, ${formatNumber(xyz[1])}, ${formatNumber(xyz[2])}]
rpy  = [${formatNumber(rpy[0])}, ${formatNumber(rpy[1])}, ${formatNumber(rpy[2])}]
grip = ${gripper}
time = ${timeText}`;
            }

            function renderJointState(position) {
                const joints = position && position.joints ? position.joints : null;
                if (!joints) {
                    jointReadout.textContent = "Robot joints unavailable";
                    return;
                }

                jointReadout.textContent =
`shoulder_pan  = ${formatJointDisplayValue("shoulder_pan", joints.shoulder_pan)}
shoulder_lift = ${formatJointDisplayValue("shoulder_lift", joints.shoulder_lift)}
elbow_flex    = ${formatJointDisplayValue("elbow_flex", joints.elbow_flex)}
wrist_flex    = ${formatJointDisplayValue("wrist_flex", joints.wrist_flex)}
wrist_roll    = ${formatJointDisplayValue("wrist_roll", joints.wrist_roll)}
gripper       = ${formatJointDisplayValue("gripper", joints.gripper)}`;
            }

            function applyRobotPose(position, { syncPoseInputs = false, syncJointInputs = false } = {}) {
                state.lastRobotPose = position;
                renderRobotPose(position);
                renderJointState(position);
                if (syncPoseInputs || autoSyncToggle.checked) {
                    updatePoseInputs(position);
                }
                if (syncJointInputs || autoSyncJointToggle.checked) {
                    updateJointInputs(position);
                }
            }

            function connectRobotState() {
                closeRobotSocket();

                const protocol = window.location.protocol === "https:" ? "wss:" : "ws:";
                const socket = new WebSocket(`${protocol}//${window.location.host}/ws/robot/state`);
                state.robotSocket = socket;
                robotMeta.textContent = "Connecting...";

                socket.onopen = () => {
                    robotMeta.textContent = "Robot state connected";
                    jointMeta.textContent = "Joint state connected";
                };

                socket.onmessage = (event) => {
                    const payload = JSON.parse(event.data);
                    if (payload.type === "state" && payload.data) {
                        const timeText = new Date(payload.timestamp * 1000).toLocaleTimeString();
                        robotMeta.textContent = `Live state | ${timeText}`;
                        jointMeta.textContent = `Live state | ${timeText}`;
                        applyRobotPose(payload.data);
                    } else if (payload.type === "status") {
                        const kinematicsReason = payload.kinematics && payload.kinematics.reason
                            ? ` | kinematics: ${payload.kinematics.reason}`
                            : "";
                        const statusText = payload.connected
                            ? "Connected"
                            : `Robot not connected${kinematicsReason}`;
                        robotMeta.textContent = statusText;
                        jointMeta.textContent = statusText;
                    } else if (payload.type === "error") {
                        const errorText = `Error: ${payload.message}`;
                        robotMeta.textContent = errorText;
                        jointMeta.textContent = errorText;
                    }
                };

                socket.onerror = () => {
                    robotMeta.textContent = "Robot state WebSocket error";
                    jointMeta.textContent = "Robot state WebSocket error";
                };

                socket.onclose = () => {
                    if (state.robotSocket === socket) {
                        robotMeta.textContent = "Robot state disconnected";
                        jointMeta.textContent = "Robot state disconnected";
                    }
                };
            }

            async function fetchCurrentRobotPosition() {
                const response = await fetch("/api/robot/position");
                const result = await response.json().catch(() => ({}));
                if (!response.ok) {
                    const detailMessage = getErrorDetailMessage(result.detail);
                    throw new Error(detailMessage || `HTTP ${response.status}`);
                }
                return result;
            }

            async function syncCurrentPose() {
                setCommandStatus("正在同步当前 XYZ...");
                try {
                    const payload = await fetchCurrentRobotPosition();
                    applyRobotPose(payload, { syncPoseInputs: true });
                    setCommandStatus("已同步当前 XYZ 到输入框。", "success");
                } catch (error) {
                    setCommandStatus(`同步失败：${error.message}`, "error");
                }
            }

            async function syncCurrentJoints() {
                setJointCommandStatus("正在同步当前关节角...");
                try {
                    const payload = await fetchCurrentRobotPosition();
                    applyRobotPose(payload, { syncJointInputs: true });
                    setJointCommandStatus("已同步当前关节角到输入框。", "success");
                } catch (error) {
                    setJointCommandStatus(`同步失败：${error.message}`, "error");
                }
            }

            async function sendMovePose(event) {
                event.preventDefault();

                const payload = {
                    x: Number(poseInputs.x.value),
                    y: Number(poseInputs.y.value),
                    z: Number(poseInputs.z.value)
                };

                const gripperText = poseInputs.gripper.value.trim();
                if (gripperText !== "") {
                    payload.gripper = Math.round(Number(gripperText));
                }

                for (const [key, value] of Object.entries(payload)) {
                    if (typeof value === "number" && Number.isNaN(value)) {
                        setCommandStatus(`字段 ${key} 不是有效数字。`, "error");
                        return;
                    }
                }

                sendPoseBtn.disabled = true;
                setCommandStatus("正在发送 move/xyz 命令...");

                try {
                    const response = await fetch("/api/robot/move/xyz", {
                        method: "POST",
                        headers: {
                            "Content-Type": "application/json"
                        },
                        body: JSON.stringify(payload)
                    });

                    const result = await response.json().catch(() => ({}));
                    if (!response.ok) {
                        throw new Error(getErrorDetailMessage(result.detail) || `HTTP ${response.status}`);
                    }

                    const suffix = result.ik_error
                        ? ` IK error: ${JSON.stringify(result.ik_error)}`
                        : "";
                    setCommandStatus(`${result.message || "命令已发送。"}${suffix}`, result.success ? "success" : "error");

                    setTimeout(() => {
                        syncCurrentPose();
                    }, 300);
                } catch (error) {
                    setCommandStatus(`发送失败：${error.message}`, "error");
                } finally {
                    sendPoseBtn.disabled = false;
                }
            }

            async function sendMoveJoint(event) {
                event.preventDefault();

                const payload = {};
                for (const jointName of jointNames) {
                    const rawValue = jointInputs[jointName].value.trim();
                    if (rawValue === "") {
                        continue;
                    }
                    const numericValue = Number(rawValue);
                    if (Number.isNaN(numericValue)) {
                        setJointCommandStatus(`字段 ${jointName} 不是有效数字。`, "error");
                        return;
                    }
                    payload[jointName] = jointName === "gripper"
                        ? Math.round(numericValue)
                        : numericValue;
                }

                if (Object.keys(payload).length === 0) {
                    setJointCommandStatus("请至少输入一个关节角。", "error");
                    return;
                }

                sendJointBtn.disabled = true;
                setJointCommandStatus("正在发送 move/joint 命令...");

                try {
                    const response = await fetch("/api/robot/move/joint", {
                        method: "POST",
                        headers: {
                            "Content-Type": "application/json"
                        },
                        body: JSON.stringify(payload)
                    });

                    const result = await response.json().catch(() => ({}));
                    if (!response.ok) {
                        throw new Error(getErrorDetailMessage(result.detail) || `HTTP ${response.status}`);
                    }

                    setJointCommandStatus(result.message || "关节命令已发送。", result.success ? "success" : "error");
                    setTimeout(() => {
                        syncCurrentJoints();
                    }, 300);
                } catch (error) {
                    setJointCommandStatus(`发送失败：${error.message}`, "error");
                } finally {
                    sendJointBtn.disabled = false;
                }
            }

            async function restoreSafePosition() {
                restoreSafeBtn.disabled = true;
                setJointCommandStatus("正在恢复安全位置...");

                try {
                    const response = await fetch("/api/robot/safe_position/restore", {
                        method: "POST"
                    });

                    const result = await response.json().catch(() => ({}));
                    if (!response.ok) {
                        throw new Error(getErrorDetailMessage(result.detail) || `HTTP ${response.status}`);
                    }

                    setJointCommandStatus(
                        `${result.message || "已恢复安全位置。"}（按保存的关节角执行）`,
                        result.success ? "success" : "error"
                    );
                    setTimeout(() => {
                        syncCurrentJoints();
                    }, 300);
                } catch (error) {
                    setJointCommandStatus(`恢复失败：${error.message}`, "error");
                } finally {
                    restoreSafeBtn.disabled = false;
                }
            }

            async function setTorque(enabled) {
                torqueEnableBtn.disabled = true;
                torqueDisableBtn.disabled = true;
                setStatus(enabled ? "正在使能电机..." : "正在失能电机...");

                try {
                    const response = await fetch("/api/robot/torque", {
                        method: "POST",
                        headers: {
                            "Content-Type": "application/json"
                        },
                        body: JSON.stringify({ enabled })
                    });

                    const result = await response.json().catch(() => ({}));
                    if (!response.ok) {
                        throw new Error(getErrorDetailMessage(result.detail) || `HTTP ${response.status}`);
                    }

                    const message = result.message || (enabled ? "Torque enabled" : "Torque disabled");
                    setStatus(message);
                    setJointCommandStatus(message, result.success ? "success" : "error");
                } catch (error) {
                    const message = `扭矩切换失败：${error.message}`;
                    setStatus(message);
                    setJointCommandStatus(message, "error");
                } finally {
                    torqueEnableBtn.disabled = false;
                    torqueDisableBtn.disabled = false;
                }
            }

            function buildSources(cameras) {
                const cameraMap = new Map(cameras.map((camera) => [camera.id, camera]));
                const sources = [];

                if (cameraMap.has("usb")) {
                    sources.push({
                        value: "usb",
                        label: cameraMap.get("usb").name,
                        rgbId: "usb",
                        depthId: null
                    });
                }

                if (cameraMap.has("orbbec_rgb")) {
                    sources.push({
                        value: "orbbec_rgb",
                        label: cameraMap.has("orbbec_depth") ? "Orbbec RGB + Depth" : cameraMap.get("orbbec_rgb").name,
                        rgbId: "orbbec_rgb",
                        depthId: cameraMap.has("orbbec_depth") ? "orbbec_depth" : null
                    });
                }

                for (const camera of cameras) {
                    if (["usb", "orbbec_rgb", "orbbec_depth"].includes(camera.id)) {
                        continue;
                    }
                    sources.push({
                        value: camera.id,
                        label: camera.name || camera.id,
                        rgbId: camera.type === "depth" ? null : camera.id,
                        depthId: camera.type === "depth" ? camera.id : null
                    });
                }

                if (cameraMap.has("orbbec_depth") && !cameraMap.has("orbbec_rgb")) {
                    sources.push({
                        value: "orbbec_depth",
                        label: cameraMap.get("orbbec_depth").name,
                        rgbId: null,
                        depthId: "orbbec_depth"
                    });
                }

                return sources.filter((source) => source.rgbId || source.depthId);
            }

            function renderSourceOptions() {
                selectEl.innerHTML = "";

                if (state.sources.length === 0) {
                    selectEl.disabled = true;
                    const option = document.createElement("option");
                    option.textContent = "No cameras available";
                    selectEl.appendChild(option);
                    emptyStateEl.hidden = false;
                    emptyStateEl.textContent = "No active cameras found. Check /api/camera/list and device status.";
                    rgbPanel.classList.add("hidden");
                    depthPanel.classList.add("hidden");
                    return;
                }

                for (const source of state.sources) {
                    const option = document.createElement("option");
                    option.value = source.value;
                    option.textContent = source.label;
                    selectEl.appendChild(option);
                }

                selectEl.disabled = false;
                emptyStateEl.hidden = true;
            }

            function attachStream(socketKey, cameraId, imageEl, metaEl, titleEl, titlePrefix) {
                const protocol = window.location.protocol === "https:" ? "wss:" : "ws:";
                const socket = new WebSocket(`${protocol}//${window.location.host}/ws/camera/${cameraId}`);
                state.cameraSockets[socketKey] = socket;

                titleEl.textContent = `${titlePrefix}: ${cameraId}`;
                metaEl.textContent = "Connecting...";

                socket.onopen = () => {
                    metaEl.textContent = "Connected";
                    setStatus(`Streaming ${cameraId}`);
                };

                socket.onmessage = (event) => {
                    const payload = JSON.parse(event.data);
                    if (payload.type === "frame") {
                        imageEl.src = "data:image/jpeg;base64," + payload.data;
                        const timeText = new Date(payload.timestamp * 1000).toLocaleTimeString();
                        metaEl.textContent = `Frame ${payload.frame_id} | ${timeText}`;
                    } else if (payload.type === "status") {
                        metaEl.textContent = payload.message || "Waiting for frames...";
                    } else if (payload.type === "error") {
                        metaEl.textContent = `Error: ${payload.message}`;
                    }
                };

                socket.onerror = () => {
                    metaEl.textContent = "WebSocket error";
                };

                socket.onclose = () => {
                    if (state.cameraSockets[socketKey] === socket) {
                        metaEl.textContent = "Disconnected";
                    }
                };
            }

            function startSelectedSource() {
                closeCameraSockets();

                const selected = state.sources.find((source) => source.value === selectEl.value);
                if (!selected) {
                    rgbPanel.classList.add("hidden");
                    depthPanel.classList.add("hidden");
                    emptyStateEl.hidden = false;
                    emptyStateEl.textContent = "Select a camera source to start preview.";
                    setStatus("No camera selected");
                    return;
                }

                emptyStateEl.hidden = true;
                setStatus(`Preparing ${selected.label}`);

                if (selected.rgbId) {
                    rgbPanel.classList.remove("hidden");
                    rgbImage.removeAttribute("src");
                    attachStream("rgb", selected.rgbId, rgbImage, rgbMeta, rgbTitle, "RGB");
                } else {
                    rgbPanel.classList.add("hidden");
                }

                if (selected.depthId) {
                    depthPanel.classList.remove("hidden");
                    depthImage.removeAttribute("src");
                    attachStream("depth", selected.depthId, depthImage, depthMeta, depthTitle, "Depth");
                } else {
                    depthPanel.classList.add("hidden");
                }
            }

            async function loadCameras() {
                setStatus("Loading camera list...");
                selectEl.disabled = true;
                closeCameraSockets();

                try {
                    const response = await fetch("/api/camera/list");
                    if (!response.ok) {
                        throw new Error(`HTTP ${response.status}`);
                    }

                    const payload = await response.json();
                    state.sources = buildSources(payload.cameras || []);
                    renderSourceOptions();

                    if (state.sources.length > 0) {
                        selectEl.value = state.sources[0].value;
                        startSelectedSource();
                    } else {
                        setStatus("No cameras available");
                    }
                } catch (error) {
                    state.sources = [];
                    renderSourceOptions();
                    emptyStateEl.hidden = false;
                    emptyStateEl.textContent = `Failed to load camera list: ${error.message}`;
                    setStatus("Unable to load cameras");
                }
            }

            selectEl.addEventListener("change", startSelectedSource);
            refreshBtn.addEventListener("click", loadCameras);
            torqueEnableBtn.addEventListener("click", () => setTorque(true));
            torqueDisableBtn.addEventListener("click", () => setTorque(false));
            syncPoseBtn.addEventListener("click", syncCurrentPose);
            poseForm.addEventListener("submit", sendMovePose);
            syncJointBtn.addEventListener("click", syncCurrentJoints);
            jointForm.addEventListener("submit", sendMoveJoint);
            restoreSafeBtn.addEventListener("click", restoreSafePosition);
            window.addEventListener("beforeunload", () => {
                closeCameraSockets();
                closeRobotSocket();
            });

            connectRobotState();
            loadCameras();
        </script>
    </body>
    </html>
    """
    return HTMLResponse(content=html_content)


@app.get("/health")
async def health_check():
    """Health check endpoint"""
    robot_status = "connected" if (robot_ctrl and robot_ctrl.is_connected()) else "disconnected"
    camera_status = "running" if (camera_mgr and camera_mgr._running) else "stopped"
    
    return {
        "status": "ok",
        "robot": robot_status,
        "cameras": camera_status
    }


if __name__ == "__main__":
    import uvicorn
    uvicorn.run(
        "src.main:app",
        host=settings.host,
        port=settings.port,
        reload=settings.debug
    )
