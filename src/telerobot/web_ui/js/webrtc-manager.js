/**
 * WebRTC Connection Manager
 * Handles WebRTC connections to camera streams from the server
 */
const WebRTCManager = {
  serverUrl: window.location.origin,
  connections: {},

  /**
   * Fetch the list of available cameras from the server
   * @returns {Promise<string[]>} Array of camera names
   */
  async getCameras() {
    try {
      const response = await fetch(`${this.serverUrl}/cameras`);
      return await response.json();
    } catch (error) {
      console.error('Failed to fetch cameras:', error);
      return [];
    }
  },

  /**
   * Connect to a camera stream via WebRTC
   * @param {string} cameraName - The name of the camera to connect to
   * @param {HTMLVideoElement} videoElement - The video element to stream to
   * @returns {Promise<boolean>} True if connection was successful
   */
  async connectToCamera(cameraName, videoElement, signal) {
    let pc;
    try {
      pc = new RTCPeerConnection({
        iceServers: [{ urls: 'stun:stun.l.google.com:19302' }]
      });

      signal.addEventListener('abort', () => pc.close(), { once: true });
      signal.throwIfAborted();

      pc.ontrack = (event) => {
        console.log(`Received track for camera: ${cameraName}`);
        videoElement.srcObject = event.streams[0] || new MediaStream([event.track]);
        videoElement.play().catch(e => console.log('Autoplay prevented:', e));
      };

      pc.oniceconnectionstatechange = () => {
        console.log(`ICE state for ${cameraName}: ${pc.iceConnectionState}`);
      };

      // Create offer
      pc.addTransceiver('video', { direction: 'recvonly' });
      const offer = await pc.createOffer();
      await pc.setLocalDescription(offer);

      // Include gathered candidates without letting an unreachable STUN server stall LAN playback.
      await new Promise(resolve => {
        const timeout = setTimeout(finishGathering, 1500);
        function finishGathering() {
          clearTimeout(timeout);
          pc.removeEventListener('icegatheringstatechange', checkGathering);
          signal.removeEventListener('abort', finishGathering);
          resolve();
        }
        function checkGathering() {
          if (pc.iceGatheringState === 'complete') finishGathering();
        }
        pc.addEventListener('icegatheringstatechange', checkGathering);
        signal.addEventListener('abort', finishGathering, { once: true });
        checkGathering();
      });

      // Send offer to server
      const response = await fetch(`${this.serverUrl}/offer`, {
        method: 'POST',
        signal,
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          sdp: pc.localDescription.sdp,
          type: pc.localDescription.type,
          camera: cameraName
        })
      });

      if (!response.ok) throw new Error(`Signaling returned HTTP ${response.status}`);
      const answer = await response.json();
      await pc.setRemoteDescription(new RTCSessionDescription(answer));

      this.connections[cameraName] = pc;
      console.log(`Connected to camera: ${cameraName}`);
      return true;
    } catch (error) {
      pc?.close();
      if (signal.aborted) return false;
      console.error(`Failed to connect to camera ${cameraName}:`, error);
      return false;
    }
  },

  /**
   * Disconnect from a camera stream
   * @param {string} cameraName - The name of the camera to disconnect from
   */
  disconnect(cameraName) {
    if (this.connections[cameraName]) {
      this.connections[cameraName].close();
      delete this.connections[cameraName];
      console.log(`Disconnected from camera: ${cameraName}`);
    }
  },

  /**
   * Disconnect from all camera streams
   */
  disconnectAll() {
    Object.keys(this.connections).forEach(cameraName => {
      this.disconnect(cameraName);
    });
  }
};

// Export for use in other modules
window.WebRTCManager = WebRTCManager;
