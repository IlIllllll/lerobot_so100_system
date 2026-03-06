"""
Robot control API endpoints
"""
from fastapi import APIRouter, HTTPException
from pydantic import BaseModel, Field
from typing import Optional, Dict
import logging

logger = logging.getLogger("robot_api")
router = APIRouter(prefix="/api/robot", tags=["robot"])

# Global robot controller (injected by main app)
robot_controller = None


def set_robot_controller(controller):
    """Set global robot controller instance"""
    global robot_controller
    robot_controller = controller


class JointsMoveRequest(BaseModel):
    """Joint movement request with one or more joint angles"""
    shoulder_pan: Optional[float] = None
    shoulder_lift: Optional[float] = None
    elbow_flex: Optional[float] = None
    wrist_flex: Optional[float] = None
    wrist_roll: Optional[float] = None
    gripper: Optional[float] = None


class XYZMoveRequest(BaseModel):
    """Cartesian movement request"""
    x: float = Field(..., description="X position in meters")
    y: float = Field(..., description="Y position in meters")
    z: float = Field(..., description="Z position in meters")
    gripper: Optional[float] = Field(None, description="Gripper position 0-100%")


class PoseMoveRequest(BaseModel):
    """Cartesian pose movement request"""
    x: float = Field(..., description="X position in meters")
    y: float = Field(..., description="Y position in meters")
    z: float = Field(..., description="Z position in meters")
    roll: float = Field(..., description="Roll in radians")
    pitch: float = Field(..., description="Pitch in radians")
    yaw: float = Field(..., description="Yaw in radians")
    gripper: Optional[float] = Field(None, description="Gripper position 0-100%")


class RelativeMoveRequest(BaseModel):
    """Relative movement request"""
    dx: float = Field(0.0, description="X offset in meters")
    dy: float = Field(0.0, description="Y offset in meters")
    dz: float = Field(0.0, description="Z offset in meters")
    droll: float = Field(0.0, description="Roll offset in radians")
    dpitch: float = Field(0.0, description="Pitch offset in radians")
    dyaw: float = Field(0.0, description="Yaw offset in radians")


class TorqueRequest(BaseModel):
    """Torque control request"""
    enabled: bool = Field(..., description="Enable or disable torque")


JOINT_NAMES = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]


def _extract_joint_targets(request: JointsMoveRequest) -> Dict[str, float]:
    """Build a joint target dictionary from an API request."""
    joints = {}
    for joint_name in JOINT_NAMES:
        value = getattr(request, joint_name)
        if value is not None:
            joints[joint_name] = value
    return joints


# Endpoints
@router.get("/status")
async def get_status():
    """Get robot connection status"""
    if not robot_controller:
        raise HTTPException(status_code=503, detail="Robot controller not initialized")
    
    try:
        connected = robot_controller.is_connected()
        
        if connected:
            position = robot_controller.get_position()
            return {
                "connected": True,
                "position": position
            }
        else:
            return {
                "connected": False,
                "position": None
            }
    except Exception as e:
        logger.error(f"Error getting status: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@router.get("/position")
async def get_position():
    """Get current robot position"""
    if not robot_controller:
        raise HTTPException(status_code=503, detail="Robot controller not initialized")
    
    if not robot_controller.is_connected():
        raise HTTPException(status_code=503, detail="Robot not connected")
    
    try:
        position = robot_controller.get_position()
        return position
    except Exception as e:
        logger.error(f"Error getting position: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@router.post("/move/joint")
async def move_joint(request: JointsMoveRequest):
    """Move one or more joints using explicit joint-angle inputs"""
    if not robot_controller:
        raise HTTPException(status_code=503, detail="Robot controller not initialized")
    
    if not robot_controller.is_connected():
        raise HTTPException(status_code=503, detail="Robot not connected")
    
    joints = _extract_joint_targets(request)
    if not joints:
        raise HTTPException(status_code=400, detail="No joint positions specified")

    try:
        success = robot_controller.move_joints(joints)
        return {
            "success": success,
            "message": f"Moved {len(joints)} joints",
            "joints": joints
        }
    except Exception as e:
        logger.error(f"Error moving joint set: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@router.post("/move/joints")
async def move_joints(request: JointsMoveRequest):
    """Move multiple joints"""
    if not robot_controller:
        raise HTTPException(status_code=503, detail="Robot controller not initialized")
    
    if not robot_controller.is_connected():
        raise HTTPException(status_code=503, detail="Robot not connected")
    
    joints = _extract_joint_targets(request)
    if not joints:
        raise HTTPException(status_code=400, detail="No joint positions specified")
    
    try:
        success = robot_controller.move_joints(joints)
        return {
            "success": success,
            "message": f"Moved {len(joints)} joints",
            "joints": joints
        }
    except Exception as e:
        logger.error(f"Error moving joints: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@router.post("/move/xyz")
async def move_xyz(request: XYZMoveRequest):
    """Move end-effector to XYZ position using IK"""
    if not robot_controller:
        raise HTTPException(status_code=503, detail="Robot controller not initialized")
    
    if not robot_controller.is_connected():
        raise HTTPException(status_code=503, detail="Robot not connected")
    
    try:
        success, ik_error = robot_controller.move_xyz(
            request.x, request.y, request.z, request.gripper
        )
        return {
            "success": success,
            "message": f"Moved to [{request.x:.3f}, {request.y:.3f}, {request.z:.3f}]",
            "ik_error": ik_error
        }
    except Exception as e:
        logger.error(f"Error moving XYZ: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@router.post("/move/pose")
async def move_pose(request: PoseMoveRequest):
    """Move end-effector to XYZ + RPY pose using IK"""
    if not robot_controller:
        raise HTTPException(status_code=503, detail="Robot controller not initialized")

    if not robot_controller.is_connected():
        raise HTTPException(status_code=503, detail="Robot not connected")

    try:
        success, ik_error = robot_controller.move_pose(
            request.x,
            request.y,
            request.z,
            request.roll,
            request.pitch,
            request.yaw,
            request.gripper,
        )
        return {
            "success": success,
            "message": (
                f"Moved to pose [{request.x:.3f}, {request.y:.3f}, {request.z:.3f}] "
                f"rpy=[{request.roll:.3f}, {request.pitch:.3f}, {request.yaw:.3f}]"
            ),
            "ik_error": ik_error,
        }
    except Exception as e:
        logger.error(f"Error moving pose: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@router.post("/move/relative")
async def move_relative(request: RelativeMoveRequest):
    """Move relative to current position"""
    if not robot_controller:
        raise HTTPException(status_code=503, detail="Robot controller not initialized")
    
    if not robot_controller.is_connected():
        raise HTTPException(status_code=503, detail="Robot not connected")
    
    try:
        success, ik_error = robot_controller.move_relative(
            request.dx,
            request.dy,
            request.dz,
            request.droll,
            request.dpitch,
            request.dyaw,
        )
        return {
            "success": success,
            "message": (
                f"Moved by xyz=[{request.dx:.3f}, {request.dy:.3f}, {request.dz:.3f}] "
                f"rpy=[{request.droll:.3f}, {request.dpitch:.3f}, {request.dyaw:.3f}]"
            ),
            "ik_error": ik_error
        }
    except Exception as e:
        logger.error(f"Error moving relative: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@router.post("/torque")
async def set_torque(request: TorqueRequest):
    """Enable or disable motor torque"""
    if not robot_controller:
        raise HTTPException(status_code=503, detail="Robot controller not initialized")
    
    if not robot_controller.is_connected():
        raise HTTPException(status_code=503, detail="Robot not connected")
    
    try:
        success = robot_controller.set_torque(request.enabled)
        return {
            "success": success,
            "message": f"Torque {'enabled' if request.enabled else 'disabled'}"
        }
    except Exception as e:
        logger.error(f"Error setting torque: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@router.get("/safe_position")
async def get_safe_position():
    """Get saved safe position"""
    if not robot_controller:
        raise HTTPException(status_code=503, detail="Robot controller not initialized")
    
    safe_pos = robot_controller.get_safe_position()
    if not safe_pos:
        raise HTTPException(status_code=404, detail="No safe position available")
    
    return {"position": safe_pos}


@router.post("/safe_position/record")
async def record_safe_position():
    """Record current position as safe position"""
    if not robot_controller:
        raise HTTPException(status_code=503, detail="Robot controller not initialized")
    
    if not robot_controller.is_connected():
        raise HTTPException(status_code=503, detail="Robot not connected")
    
    try:
        position = robot_controller.record_safe_position()
        return {
            "success": True,
            "message": "Safe position recorded",
            "position": position
        }
    except Exception as e:
        logger.error(f"Error recording safe position: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@router.post("/safe_position/restore")
async def restore_safe_position():
    """Move to saved safe position"""
    if not robot_controller:
        raise HTTPException(status_code=503, detail="Robot controller not initialized")
    
    if not robot_controller.is_connected():
        raise HTTPException(status_code=503, detail="Robot not connected")
    
    try:
        success = robot_controller.move_to_safe_position()
        return {
            "success": success,
            "message": "Moved to safe position"
        }
    except Exception as e:
        logger.error(f"Error restoring safe position: {e}")
        raise HTTPException(status_code=500, detail=str(e))
