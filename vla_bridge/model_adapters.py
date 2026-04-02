#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
OpenArm VLA Bridge — Model Adapters
Issue #14: Real VLA model integration

Adapter base class and implementations for Pi0.5 and ACT models.
Each adapter translates model-specific output into the standard
(16,) action format: [left_q(7), right_q(7), left_grip(1), right_grip(1)]
"""

from abc import ABC, abstractmethod
from typing import Dict, Any, Optional
import numpy as np


class VLAModelAdapter(ABC):
    """
    Base class for VLA model adapters.
    
    Subclass this to integrate different VLA models (Pi0.5, ACT, Octo, etc.).
    Each adapter must implement:
      - load_model(): Load checkpoint and initialize inference
      - predict(): Run inference on an observation dict
      - get_action_mode(): Return whether outputs are absolute, delta, or EE pose
    """
    
    @abstractmethod
    def load_model(self, checkpoint_path: str, **kwargs) -> None:
        """Load model weights from checkpoint."""
        pass
    
    @abstractmethod
    def predict(self, observation: Dict[str, Any]) -> np.ndarray:
        """
        Run inference on a single observation.
        
        Args:
            observation: Dict from ObservationBuilder.get_observation()
        
        Returns:
            np.ndarray of shape (16,): [left_q(7), right_q(7), left_grip(1), right_grip(1)]
        """
        pass
    
    @abstractmethod
    def get_action_mode(self) -> str:
        """Return 'absolute', 'delta', or 'ee_pose'."""
        pass


class OpenPIAdapter(VLAModelAdapter):
    """
    Adapter for Physical Intelligence Pi0 / Pi0.5 model via OpenPI.
    
    Pi0.5 outputs absolute joint positions in normalized [-1, 1] space.
    Requires a running OpenPI inference server (GPU).
    
    Setup:
        # Start OpenPI server (on GPU machine):
        python -m openpi.serve --checkpoint /path/to/pi0.5.ckpt --port 8000
    """
    
    def __init__(self, server_url: str = "http://localhost:8000"):
        self.server_url = server_url
        self.model = None
        self._session = None
    
    def load_model(self, checkpoint_path: str = "", **kwargs) -> None:
        """Connect to OpenPI inference server."""
        try:
            import requests
            self._session = requests.Session()
            # Verify server is up
            response = self._session.get(f"{self.server_url}/health")
            if response.status_code == 200:
                print(f"Connected to OpenPI server at {self.server_url}")
            else:
                raise ConnectionError(f"Server returned {response.status_code}")
        except Exception as e:
            raise ConnectionError(
                f"Cannot connect to OpenPI server at {self.server_url}: {e}\n"
                "Start the server with: python -m openpi.serve --checkpoint <path>")
    
    def predict(self, observation: Dict[str, Any]) -> np.ndarray:
        """
        Send observation to OpenPI server and get action.
        
        The server expects:
            - image: base64-encoded JPEG
            - state: list of joint angles
        """
        import base64
        import json
        import cv2
        
        # Encode image
        image = observation['images']['head_camera']
        _, buffer = cv2.imencode('.jpg', cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
        image_b64 = base64.b64encode(buffer).decode('utf-8')
        
        # Build request
        payload = {
            'image': image_b64,
            'state': observation['state'].tolist(),
        }
        
        response = self._session.post(
            f"{self.server_url}/predict",
            json=payload,
            timeout=1.0)  # 1s timeout for real-time control
        
        result = response.json()
        action = np.array(result['action'])
        
        return action
    
    def get_action_mode(self) -> str:
        return "absolute"


class ACTAdapter(VLAModelAdapter):
    """
    Adapter for Action Chunking Transformer (ACT) model.
    
    ACT outputs joint position chunks (typically 100 steps at once).
    This adapter returns one step at a time from the chunk.
    
    Reference: https://github.com/tonyzhaozh/act
    """
    
    def __init__(self):
        self.model = None
        self._action_chunk: Optional[np.ndarray] = None
        self._chunk_index: int = 0
        self._chunk_size: int = 100
    
    def load_model(self, checkpoint_path: str, **kwargs) -> None:
        """Load ACT model checkpoint."""
        # TODO: Implement actual ACT model loading
        # from act.policy import ACTPolicy
        # self.model = ACTPolicy.load(checkpoint_path)
        print(f"ACT adapter: would load from {checkpoint_path}")
        print("NOTE: ACT model loading not yet implemented")
    
    def predict(self, observation: Dict[str, Any]) -> np.ndarray:
        """
        Run ACT inference. Returns one step from the action chunk.
        Re-plans when chunk is exhausted.
        """
        if self._action_chunk is None or self._chunk_index >= self._chunk_size:
            # Need new chunk
            self._action_chunk = self._infer_chunk(observation)
            self._chunk_index = 0
        
        action = self._action_chunk[self._chunk_index]
        self._chunk_index += 1
        
        return action
    
    def _infer_chunk(self, observation: Dict[str, Any]) -> np.ndarray:
        """Run full ACT inference to get action chunk."""
        if self.model is None:
            # Return mock data
            return np.zeros((self._chunk_size, 16))
        
        # TODO: Implement actual ACT inference
        # chunk = self.model.predict(observation)
        # return chunk  # shape (chunk_size, action_dim)
        return np.zeros((self._chunk_size, 16))
    
    def get_action_mode(self) -> str:
        return "absolute"
