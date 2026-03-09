"""
WebSocket handlers for real-time streaming
"""
from fastapi import APIRouter, WebSocket, WebSocketDisconnect
import asyncio
import json
import base64
import logging
import time

logger = logging.getLogger("websocket")
router = APIRouter(tags=["websocket"])

# Global managers (injected by main app)
robot_controller = None
camera_manager = None


def set_controllers(robot_ctrl, camera_mgr):
    """Set global controller instances"""
    global robot_controller, camera_manager
    robot_controller = robot_ctrl
    camera_manager = camera_mgr


@router.websocket("/ws/robot/state")
async def robot_state_stream(websocket: WebSocket):
    """Stream robot state updates"""
    await websocket.accept()
    logger.info("Robot state WebSocket connected")
    
    try:
        while True:
            if robot_controller and robot_controller.is_connected():
                try:
                    position = robot_controller.get_position()
                    await websocket.send_json({
                        "type": "state",
                        "data": position,
                        "timestamp": time.time()
                    })
                except Exception as e:
                    logger.error(f"Error getting robot state: {e}")
                    await websocket.send_json({
                        "type": "error",
                        "message": str(e)
                    })
            else:
                kinematics = (
                    robot_controller.get_kinematics_status()
                    if robot_controller
                    else {"available": False, "reason": "Robot controller not initialized"}
                )
                await websocket.send_json({
                    "type": "status",
                    "connected": False,
                    "kinematics": kinematics,
                })
            
            await asyncio.sleep(0.1)  # 10Hz update rate
            
    except WebSocketDisconnect:
        logger.info("Robot state WebSocket disconnected")
    except Exception as e:
        logger.error(f"WebSocket error: {e}")


@router.websocket("/ws/camera/{camera_id}")
async def camera_stream(websocket: WebSocket, camera_id: str):
    """
    Stream camera frames
    
    Args:
        camera_id: "usb", "orbbec_rgb", or "orbbec_depth"
    """
    await websocket.accept()
    logger.info(f"Camera WebSocket connected: {camera_id}")
    
    if camera_id not in ["usb", "orbbec_rgb", "orbbec_depth"]:
        await websocket.send_json({
            "type": "error",
            "message": f"Invalid camera_id: {camera_id}"
        })
        await websocket.close()
        return
    
    try:
        frame_count = 0
        while True:
            if camera_manager:
                try:
                    result = camera_manager.get_frame_jpeg(camera_id)
                    if result:
                        jpeg_bytes, timestamp = result
                        
                        # Encode to base64
                        base64_data = base64.b64encode(jpeg_bytes).decode('utf-8')
                        
                        await websocket.send_json({
                            "type": "frame",
                            "camera_id": camera_id,
                            "data": base64_data,
                            "timestamp": timestamp,
                            "frame_id": frame_count
                        })
                        frame_count += 1
                    else:
                        # No frame available yet
                        await websocket.send_json({
                            "type": "status",
                            "message": "No frame available"
                        })
                except Exception as e:
                    logger.error(f"Error streaming camera {camera_id}: {e}")
                    await websocket.send_json({
                        "type": "error",
                        "message": str(e)
                    })
            else:
                await websocket.send_json({
                    "type": "error",
                    "message": "Camera manager not initialized"
                })
            
            await asyncio.sleep(1.0 / 15.0)  # 15 FPS
            
    except WebSocketDisconnect:
        logger.info(f"Camera WebSocket disconnected: {camera_id}")
    except Exception as e:
        logger.error(f"WebSocket error: {e}")
