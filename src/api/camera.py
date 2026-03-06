"""
Camera API endpoints
"""
from fastapi import APIRouter, HTTPException
from fastapi.responses import Response
import logging

logger = logging.getLogger("camera_api")
router = APIRouter(prefix="/api/camera", tags=["camera"])

# Global camera manager (injected by main app)
camera_manager = None


def set_camera_manager(manager):
    """Set global camera manager instance"""
    global camera_manager
    camera_manager = manager


@router.get("/list")
async def list_cameras():
    """Get list of available cameras"""
    if not camera_manager:
        raise HTTPException(status_code=503, detail="Camera manager not initialized")
    
    try:
        cameras = camera_manager.get_camera_list()
        return {"cameras": cameras}
    except Exception as e:
        logger.error(f"Error listing cameras: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@router.get("/status")
async def get_status():
    """Get camera status"""
    if not camera_manager:
        raise HTTPException(status_code=503, detail="Camera manager not initialized")
    
    try:
        status = camera_manager.get_status()
        return status
    except Exception as e:
        logger.error(f"Error getting camera status: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@router.get("/snapshot/{camera_id}")
async def get_snapshot(camera_id: str):
    """
    Get snapshot from camera
    
    Args:
        camera_id: "usb", "orbbec_rgb", or "orbbec_depth"
    
    Returns:
        JPEG image
    """
    if not camera_manager:
        raise HTTPException(status_code=503, detail="Camera manager not initialized")
    
    if camera_id not in ["usb", "orbbec_rgb", "orbbec_depth"]:
        raise HTTPException(status_code=400, detail="Invalid camera_id")
    
    try:
        result = camera_manager.get_frame_jpeg(camera_id)
        if not result:
            raise HTTPException(status_code=404, detail=f"No frame available from {camera_id}")
        
        jpeg_bytes, timestamp = result
        return Response(content=jpeg_bytes, media_type="image/jpeg")
        
    except HTTPException:
        raise
    except Exception as e:
        logger.error(f"Error getting snapshot: {e}")
        raise HTTPException(status_code=500, detail=str(e))
