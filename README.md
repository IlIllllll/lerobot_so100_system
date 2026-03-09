# Robot Backend Service

Background service for SO100 robot control and camera streaming via REST + WebSocket API.

## Features

- **Robot Control**: SO100 joint control + lerobot-style EE control
  - Joint-space movement
  - Cartesian (XYZ) movement with lerobot EE IK
  - Relative XYZ movement
  - Safe position management
- **Camera Streaming**: Dual camera support
  - USB camera (RGB)
  - Orbbec Gemini 2 L (RGB + Depth)
  - Real-time WebSocket streaming
  - Snapshot capture
- **Web API**: RESTful + WebSocket
  - Auto-generated documentation (Swagger/ReDoc)
  - CORS support
  - Thread-safe access

## Quick Start

### 1. Install Dependencies

```bash
cd ~/workspace/robot_backend
source ~/miniconda3/bin/activate lerobot
pip install -r requirements.txt
```

### lerobot Source Management

The backend now follows lerobot's built-in EE control approach for SO100 and only controls `x/y/z`.

- Preferred layout: add `lerobot` under `robot_backend/third_party/lerobot`
- Compatible fallback: existing local checkout at `~/workspace/lerobot`
- Runtime path resolution order: `third_party/lerobot` -> `vendor/lerobot` -> `~/workspace/lerobot`

Recommended git workflow:

```bash
cd ~/workspace/robot_backend
mkdir -p third_party
git submodule add https://github.com/huggingface/lerobot.git third_party/lerobot
git submodule update --init --recursive
```

### 2. Start Service

```bash
# Development mode (with auto-reload)
python -m uvicorn src.main:app --host 0.0.0.0 --port 8000 --reload

# Production mode
python -m uvicorn src.main:app --host 0.0.0.0 --port 8000
```

### 3. Access API

If you want to access from other devices on the same LAN, replace `localhost` with this machine's LAN IP (for example `192.168.150.54`).

- **Web Interface**: [http://localhost:8000](http://localhost:8000)
- **Camera Viewer**: [http://localhost:8000/viewer](http://localhost:8000/viewer)
- **API Docs**: [http://localhost:8000/docs](http://localhost:8000/docs)
- **Health Check**: [http://localhost:8000/health](http://localhost:8000/health)

## API Examples

### Python Client

```python
import requests

BASE_URL = "http://localhost:8000"

# Get robot status
response = requests.get(f"{BASE_URL}/api/robot/status")
print(response.json())

# Move to XYZ position
response = requests.post(
    f"{BASE_URL}/api/robot/move/xyz",
    json={"x": 0.2, "y": 0.0, "z": 0.15}
)
print(response.json())

# Get camera snapshot
response = requests.get(f"{BASE_URL}/api/camera/snapshot/usb")
with open("snapshot.jpg", "wb") as f:
    f.write(response.content)
```

### JavaScript WebSocket

```javascript
// Camera stream
const ws = new WebSocket('ws://localhost:8000/ws/camera/usb');

ws.onmessage = (event) => {
    const data = JSON.parse(event.data);
    if (data.type === 'frame') {
        const img = document.getElementById('camera-view');
        img.src = 'data:image/jpeg;base64,' + data.data;
    }
};

// Robot state stream
const robotWs = new WebSocket('ws://localhost:8000/ws/robot/state');

robotWs.onmessage = (event) => {
    const data = JSON.parse(event.data);
    console.log('Robot position:', data.data);
};
```

### pose info

safe pose

```
{"joints":{"shoulder_pan":4.395604395604396,"shoulder_lift":-14.76923076923077,"elbow_flex":10.505494505494505,"wrist_flex":81.89010989010988,"wrist_roll":9.89010989010989,"gripper":37.06835799859056},"xyz":[0.007624230872754499,-0.09911760500440311,0.05003514182997636],"rpy":[1.5956365641160255,-0.5230590602711859,-1.3352264557647457]}
```

- 向上z轴，向前y，向右x，夹爪向左可开为水平

### curl Examples

```bash
# Get robot position
curl http://localhost:8000/api/robot/position

# Move joint
curl -X POST http://localhost:8000/api/robot/move/joint \
  -H "Content-Type: application/json" \
  -d '{"joint": "shoulder_lift", "angle": -30.0}'

# Move to XYZ
curl -X POST http://localhost:8000/api/robot/move/xyz \
  -H "Content-Type: application/json" \
  -d '{"x": -0.04, "y": -0.13, "z": 0.15}'

# Disable torque so the arm can be moved by hand
curl -X POST http://localhost:8000/api/robot/torque \
  -H "Content-Type: application/json" \
  -d '{"enabled": false}'

# Re-enable torque so the arm holds position again
curl -X POST http://localhost:8000/api/robot/torque \
  -H "Content-Type: application/json" \
  -d '{"enabled": true}'

# Get camera snapshot
curl http://localhost:8000/api/camera/snapshot/usb -o snapshot.jpg

# List cameras
curl http://localhost:8000/api/camera/list
```

### Read Current Robot Joint Values

Use the position endpoint to read the robot's current joint values:

```bash
curl http://localhost:8000/api/robot/position
```

Example response:

```json
{
  "joints": {
    "shoulder_pan": 12.3,
    "shoulder_lift": -18.5,
    "elbow_flex": 42.1,
    "wrist_flex": 5.7,
    "wrist_roll": 90.0,
    "gripper": 30.0
  },
  "xyz": [0.21, 0.01, 0.16],
  "rpy": [0.0, 1.57, 0.0],
  "pose": {
    "xyz": [0.21, 0.01, 0.16],
    "rpy": [0.0, 1.57, 0.0]
  },
  "timestamp": 1710000000.0
}
```

If you only need the joint values, read the `joints` field from the JSON response.

### Torque Control Notes

- `POST /api/robot/torque` controls servo motor torque using `{"enabled": true}` or `{"enabled": false}`.
- When torque is disabled, the arm becomes soft and can be repositioned by hand.
- After re-enabling torque, read `GET /api/robot/position` before sending the next movement command so your client uses the arm's current pose.

## Configuration

Edit `src/config.py` or create `.env` file:

```bash
# Server
HOST=0.0.0.0
PORT=8000
DEBUG=false

# Robot
LEROBOT_REPO_PATH=/home/ls/workspace/lerobot
ROBOT_PORT=/dev/ttyACM0
ROBOT_URDF=/home/ls/workspace/robot_backend/third_party/SO-ARM100/Simulation/SO101/so101_new_calib.urdf
SAFE_POSITION_FILE=/home/ls/workspace/robot_backend/safe_position.json
CALIBRATION_DIR=/home/ls/.cache/lerobot/calibration/robot_backend
ROBOT_END_EFFECTOR_FRAME=gripper_frame_link
IK_POSITION_WEIGHT=1.0
IK_POSITION_TOLERANCE=0.01

# Camera
USB_CAMERA_ID=0
CAMERA_FPS=30
STREAM_QUALITY=80

# Streaming
STATE_UPDATE_HZ=10.0
CAMERA_STREAM_FPS=15

# Safety
MAX_VELOCITY=30.0
```

## Program Auto-Start Deployment

Recommended for production: deploy with `systemd` so the service starts automatically after boot and can be managed with `systemctl`.

### 1. Prepare runtime environment

```bash
cd ~/workspace/robot_backend
source ~/miniconda3/bin/activate lerobot
pip install -r requirements.txt
```

Confirm the Python interpreter used by the service:

```bash
which python
```

Expected result:

```text
/home/ls/miniconda3/envs/lerobot/bin/python
```

### 2. Create project configuration

The service loads configuration from the project root `.env` file. Create it before enabling auto-start:

```bash
cd ~/workspace/robot_backend
touch .env
```

Then edit `.env` manually using the example values shown in the `Configuration` section above.

At minimum, check these values:

- `ROBOT_PORT`: usually `/dev/ttyACM0`
- `LEROBOT_REPO_PATH`: local lerobot source checkout, usually `~/workspace/lerobot`
- `ROBOT_URDF`: absolute path to the robot URDF
- `SAFE_POSITION_FILE`: safe position persistence file, recommended inside this repo
- `CALIBRATION_DIR`: calibration cache directory
- `USB_CAMERA_ID`: USB camera index

### 3. Check device permissions

The service user must be able to access the serial port. Add the current user to the `dialout` group:

```bash
sudo usermod -a -G dialout $USER
```

After running this command, log out and log back in once, or reboot the system to make the group change effective.

You can verify the device node with:

```bash
ls -l /dev/ttyACM0
```

### 4. Review the service file

This project includes `robot_backend.service`. Before installation, verify these fields match your machine:

- `User=ls`
- `SupplementaryGroups=dialout video`
- `WorkingDirectory=/home/ls/workspace/robot_backend`
- `Environment=PATH=/home/ls/miniconda3/envs/lerobot/bin:...`
- `Environment=PYTHONUNBUFFERED=1`
- `ExecStart=/home/ls/miniconda3/envs/lerobot/bin/python -m uvicorn src.main:app --host 0.0.0.0 --port 8000`
- `Wants=network-online.target` and `After=network-online.target`

If your username, Conda path, or project path is different, edit `robot_backend.service` first.

Recommended runtime behavior in the bundled service file:

- Wait until the network stack is ready before starting
- Join `dialout` and `video` supplementary groups for robot serial and camera access
- Use `Restart=on-failure` to avoid restart loops after manual stop
- Send `SIGINT` on stop so `uvicorn` and FastAPI lifespan shutdown can exit more cleanly

### 5. Install Service

```bash
cd ~/workspace/robot_backend

# Optional: validate service file syntax first
systemd-analyze verify robot_backend.service

# Copy service file
sudo cp robot_backend.service /etc/systemd/system/

# Reload systemd
sudo systemctl daemon-reload

# Start on boot
sudo systemctl enable robot_backend

# Start service now
sudo systemctl restart robot_backend
```

### Service Management

```bash
# Check status
sudo systemctl status robot_backend

# View logs
sudo journalctl -u robot_backend -f

# Restart
sudo systemctl restart robot_backend

# Stop
sudo systemctl stop robot_backend
```

### 6. Verify auto-start deployment

After the service starts, verify both the process state and API:

```bash
# Service status
sudo systemctl status robot_backend

# Runtime logs
sudo journalctl -u robot_backend -f

# Health check
curl http://127.0.0.1:8000/health
```

If everything is normal, the health check should return a JSON similar to:

```json
{"status":"ok","robot":"connected","cameras":"running"}
```

You can also confirm whether boot auto-start has been enabled:

```bash
sudo systemctl is-enabled robot_backend
```

### 7. Verify boot auto-start

To confirm the deployment is complete, reboot once and check again:

```bash
sudo reboot
```

After the machine comes back up:

```bash
sudo systemctl status robot_backend
curl http://127.0.0.1:8000/health
```

If both commands succeed, the auto-start deployment is complete.

## API Endpoints

### Robot Control


| Method | Endpoint                           | Description                                                  |
| ------ | ---------------------------------- | ------------------------------------------------------------ |
| GET    | `/api/robot/status`                | Get connection status and position                           |
| GET    | `/api/robot/position`              | Get current position (joints + XYZ + RPY)                    |
| POST   | `/api/robot/move/joint`            | Move single joint                                            |
| POST   | `/api/robot/move/joints`           | Move multiple joints                                         |
| POST   | `/api/robot/move/xyz`              | Move to XYZ position (lerobot EE IK, no orientation control) |
| POST   | `/api/robot/move/relative`         | Move relative to current XYZ position                        |
| POST   | `/api/robot/torque`                | Enable/disable motor torque                                  |
| GET    | `/api/robot/safe_position`         | Get saved safe position                                      |
| POST   | `/api/robot/safe_position/record`  | Record current as safe                                       |
| POST   | `/api/robot/safe_position/restore` | Move to safe position                                        |


### Camera


| Method | Endpoint                    | Description            |
| ------ | --------------------------- | ---------------------- |
| GET    | `/api/camera/list`          | List available cameras |
| GET    | `/api/camera/status`        | Get camera status      |
| GET    | `/api/camera/snapshot/{id}` | Get snapshot (JPEG)    |


### WebSocket


| Endpoint                  | Description                |
| ------------------------- | -------------------------- |
| `/ws/robot/state`         | Stream robot state (10Hz)  |
| `/ws/camera/usb`          | Stream USB camera (15Hz)   |
| `/ws/camera/orbbec_rgb`   | Stream Orbbec RGB (15Hz)   |
| `/ws/camera/orbbec_depth` | Stream Orbbec depth (15Hz) |


## Project Structure

```
robot_backend/
├── src/
│   ├── main.py              # FastAPI app
│   ├── config.py            # Configuration
│   ├── api/
│   │   ├── robot.py         # Robot endpoints
│   │   ├── camera.py        # Camera endpoints
│   │   └── websocket.py     # WebSocket handlers
│   ├── modules/
│   │   ├── robot_controller.py  # SO100 device/session wrapper
│   │   ├── robot_kinematics.py  # lerobot-based FK/IK helpers
│   │   └── camera_manager.py    # Camera wrapper
│   └── utils/
│       ├── lerobot_paths.py
│       └── logger.py
├── tests/
├── third_party/            # optional git submodules, including lerobot
├── logs/
├── requirements.txt
├── robot_backend.service
└── README.md
```

## Troubleshooting

### Service won't start

```bash
# Check logs
sudo journalctl -u robot_backend -n 50

# Check serial port
ls -l /dev/ttyACM0

# Check permissions
sudo usermod -a -G dialout $USER
sudo chmod 666 /dev/ttyACM0
```

### Robot not responding

```bash
# Test the lerobot checkout manually
cd ~/workspace/lerobot
source ~/miniconda3/bin/activate lerobot
python -c "from lerobot.robots.so_follower import SO100FollowerConfig; print('lerobot import ok')"
```

### Camera not working

```bash
# Check USB camera
v4l2-ctl --list-devices

# Check Orbbec
lsusb | grep Orbbec
```

## Development

### Core files

- `src/main.py`: service startup, controller injection, FastAPI wiring
- `src/api/robot.py`: robot REST routes and request models
- `src/api/websocket.py`: real-time robot and camera streams
- `src/modules/robot_controller.py`: thread-safe SO100 connection and XYZ-only EE dispatch
- `src/modules/robot_kinematics.py`: lerobot-based FK/IK utilities for XYZ-only EE control
- `src/utils/lerobot_paths.py`: resolve lerobot source from submodule or local checkout
- `src/config.py`: hardware paths and XYZ IK parameters
- `calibrate_robot.py`: one-time calibration entrypoint

### EE Control Notes

- `GET /api/robot/position` now returns `joints`, `xyz`, `rpy`, and `pose`.
- `POST /api/robot/move/xyz` is the primary end-effector API.
- SO100 is treated as a 5-axis arm for IK; orientation is observed but not commanded.

### Run in development mode

```bash
cd ~/workspace/robot_backend
source ~/miniconda3/bin/activate lerobot
python -m uvicorn src.main:app --host 0.0.0.0 --port 8000 --reload --log-level debug
```

### Run tests

```bash
pytest tests/
```

## License

MIT

## Author

AI Assistant (so101) for Master Wang Yuhao