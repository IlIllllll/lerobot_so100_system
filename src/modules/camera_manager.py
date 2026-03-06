"""
Camera manager module - handles USB and Orbbec cameras
Thread-safe camera access with frame buffering
"""
import cv2
import numpy as np
import threading
import time
from typing import Optional, Dict, Tuple
from dataclasses import dataclass
from datetime import datetime

try:
    from pyorbbecsdk import Context, Pipeline, OBFormat
    ORBBEC_AVAILABLE = True
except ImportError:
    ORBBEC_AVAILABLE = False

from ..utils.logger import setup_logger

logger = setup_logger("camera_manager")


@dataclass
class CameraFrame:
    """Camera frame with metadata"""
    image: np.ndarray
    timestamp: float
    frame_id: int
    camera_id: str


class CameraManager:
    """Manages USB and Orbbec cameras with thread-safe access"""
    
    def __init__(
        self,
        usb_camera_id: int = 0,
        fps: int = 30,
        jpeg_quality: int = 80
    ):
        """
        Initialize camera manager
        
        Args:
            usb_camera_id: USB camera device ID
            fps: Target FPS for cameras
            jpeg_quality: JPEG compression quality (1-100)
        """
        self.usb_camera_id = usb_camera_id
        self.fps = fps
        self.jpeg_quality = jpeg_quality
        
        self._lock = threading.Lock()
        self._usb_cam: Optional[cv2.VideoCapture] = None
        self._orbbec_pipeline: Optional[Pipeline] = None
        self._orbbec_context: Optional[Context] = None
        
        self._running = False
        self._capture_thread: Optional[threading.Thread] = None
        
        # Frame buffers (latest frame for each camera)
        self._frames: Dict[str, CameraFrame] = {}
        self._frame_counters: Dict[str, int] = {
            "usb": 0,
            "orbbec_rgb": 0,
            "orbbec_depth": 0
        }
        
        logger.info(f"CameraManager initialized (usb_id={usb_camera_id}, fps={fps})")
    
    def start(self) -> bool:
        """Start camera capture"""
        with self._lock:
            if self._running:
                logger.warning("Camera capture already running")
                return True
            
            try:
                # Open USB camera
                self._usb_cam = cv2.VideoCapture(self.usb_camera_id)
                if not self._usb_cam.isOpened():
                    logger.error("Failed to open USB camera")
                    return False
                
                # Set USB camera properties
                self._usb_cam.set(cv2.CAP_PROP_FPS, self.fps)
                logger.info("✅ USB camera opened")
                
                # Open Orbbec camera
                if ORBBEC_AVAILABLE:
                    try:
                        self._orbbec_context = Context()
                        device_list = self._orbbec_context.query_devices()
                        
                        if device_list.get_count() > 0:
                            self._orbbec_pipeline = Pipeline()
                            self._orbbec_pipeline.start()
                            logger.info("✅ Orbbec camera opened")
                        else:
                            logger.warning("No Orbbec device found")
                    except Exception as e:
                        logger.warning(f"Failed to open Orbbec: {e}")
                else:
                    logger.warning("pyorbbecsdk not available")
                
                # Start capture thread
                self._running = True
                self._capture_thread = threading.Thread(target=self._capture_loop, daemon=True)
                self._capture_thread.start()
                
                logger.info("Camera capture started")
                return True
                
            except Exception as e:
                logger.error(f"Failed to start cameras: {e}")
                self._cleanup()
                return False
    
    def stop(self):
        """Stop camera capture"""
        with self._lock:
            self._running = False
        
        # Wait for capture thread
        if self._capture_thread:
            self._capture_thread.join(timeout=2.0)
        
        self._cleanup()
        logger.info("Camera capture stopped")
    
    def _cleanup(self):
        """Clean up camera resources"""
        if self._usb_cam:
            self._usb_cam.release()
            self._usb_cam = None
        
        if self._orbbec_pipeline:
            try:
                self._orbbec_pipeline.stop()
            except:
                pass
            self._orbbec_pipeline = None
        
        self._orbbec_context = None
    
    def _capture_loop(self):
        """Main capture loop (runs in separate thread)"""
        frame_time = 1.0 / self.fps
        
        while self._running:
            start_time = time.time()
            
            try:
                # Capture USB camera
                if self._usb_cam and self._usb_cam.isOpened():
                    ret, frame = self._usb_cam.read()
                    if ret:
                        self._update_frame("usb", frame)
                
                # Capture Orbbec camera
                if self._orbbec_pipeline:
                    frames = self._orbbec_pipeline.wait_for_frames(100)
                    if frames:
                        # RGB frame
                        color_frame = frames.get_color_frame()
                        if color_frame:
                            rgb_image = self._orbbec_frame_to_bgr(color_frame)
                            if rgb_image is not None:
                                self._update_frame("orbbec_rgb", rgb_image)
                        
                        # Depth frame
                        depth_frame = frames.get_depth_frame()
                        if depth_frame and depth_frame.get_format() == OBFormat.Y16:
                            depth_image = self._orbbec_depth_to_colormap(depth_frame)
                            if depth_image is not None:
                                self._update_frame("orbbec_depth", depth_image)
                
            except Exception as e:
                logger.error(f"Error in capture loop: {e}")
            
            # Maintain target FPS
            elapsed = time.time() - start_time
            sleep_time = max(0, frame_time - elapsed)
            if sleep_time > 0:
                time.sleep(sleep_time)
    
    def _update_frame(self, camera_id: str, image: np.ndarray):
        """Update frame buffer for camera"""
        with self._lock:
            self._frame_counters[camera_id] += 1
            self._frames[camera_id] = CameraFrame(
                image=image.copy(),
                timestamp=time.time(),
                frame_id=self._frame_counters[camera_id],
                camera_id=camera_id
            )
    
    def get_frame(self, camera_id: str) -> Optional[CameraFrame]:
        """
        Get latest frame from camera
        
        Args:
            camera_id: "usb", "orbbec_rgb", or "orbbec_depth"
        
        Returns:
            CameraFrame or None
        """
        with self._lock:
            return self._frames.get(camera_id)
    
    def get_frame_jpeg(self, camera_id: str) -> Optional[Tuple[bytes, float]]:
        """
        Get latest frame as JPEG bytes
        
        Args:
            camera_id: Camera identifier
        
        Returns:
            (jpeg_bytes, timestamp) or None
        """
        frame = self.get_frame(camera_id)
        if not frame:
            return None
        
        # Encode to JPEG
        encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality]
        success, buffer = cv2.imencode('.jpg', frame.image, encode_param)
        
        if not success:
            return None
        
        return buffer.tobytes(), frame.timestamp
    
    def get_camera_list(self) -> list:
        """Get list of available cameras"""
        cameras = []
        
        if self._usb_cam and self._usb_cam.isOpened():
            cameras.append({
                "id": "usb",
                "name": "USB Camera",
                "type": "rgb",
                "active": True
            })
        
        if self._orbbec_pipeline:
            cameras.append({
                "id": "orbbec_rgb",
                "name": "Orbbec RGB",
                "type": "rgb",
                "active": True
            })
            cameras.append({
                "id": "orbbec_depth",
                "name": "Orbbec Depth",
                "type": "depth",
                "active": True
            })
        
        return cameras
    
    def get_status(self) -> Dict:
        """Get camera status"""
        status = {
            "running": self._running,
            "cameras": {}
        }
        
        for camera_id in ["usb", "orbbec_rgb", "orbbec_depth"]:
            frame = self.get_frame(camera_id)
            if frame:
                status["cameras"][camera_id] = {
                    "active": True,
                    "frame_id": frame.frame_id,
                    "timestamp": frame.timestamp,
                    "age_ms": (time.time() - frame.timestamp) * 1000
                }
            else:
                status["cameras"][camera_id] = {
                    "active": False
                }
        
        return status
    
    @staticmethod
    def _orbbec_frame_to_bgr(frame) -> Optional[np.ndarray]:
        """Convert Orbbec color frame to BGR image"""
        try:
            width = frame.get_width()
            height = frame.get_height()
            color_format = frame.get_format()
            data = np.asanyarray(frame.get_data())
            
            if color_format == OBFormat.RGB:
                image = np.resize(data, (height, width, 3))
                return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            elif color_format == OBFormat.BGR:
                return np.resize(data, (height, width, 3))
            elif color_format == OBFormat.YUYV:
                image = np.resize(data, (height, width, 2))
                return cv2.cvtColor(image, cv2.COLOR_YUV2BGR_YUYV)
            elif color_format == OBFormat.MJPG:
                return cv2.imdecode(data, cv2.IMREAD_COLOR)
            else:
                logger.warning(f"Unsupported color format: {color_format}")
                return None
        except Exception as e:
            logger.error(f"Failed to convert Orbbec frame: {e}")
            return None
    
    @staticmethod
    def _orbbec_depth_to_colormap(frame) -> Optional[np.ndarray]:
        """Convert Orbbec depth frame to colormap image"""
        try:
            width = frame.get_width()
            height = frame.get_height()
            scale = frame.get_depth_scale()
            
            depth_data = np.frombuffer(frame.get_data(), dtype=np.uint16).reshape((height, width))
            depth_mm = depth_data.astype(np.float32) * scale
            
            # Filter valid depth range
            MIN_DEPTH_MM = 20
            MAX_DEPTH_MM = 10000
            depth_mm = np.where(
                (depth_mm > MIN_DEPTH_MM) & (depth_mm < MAX_DEPTH_MM),
                depth_mm,
                0
            ).astype(np.uint16)
            
            # Normalize and apply colormap
            depth_vis = cv2.normalize(depth_mm, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
            depth_colormap = cv2.applyColorMap(depth_vis, cv2.COLORMAP_JET)
            
            return depth_colormap
        except Exception as e:
            logger.error(f"Failed to convert depth frame: {e}")
            return None
