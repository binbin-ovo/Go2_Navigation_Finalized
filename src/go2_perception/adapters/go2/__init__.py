"""Read-only Go2 sensor adapter: real DDS/RTP messages -> camera frames and LiDAR clouds.

Importing this package does not import the Unitree SDK, DDS, or PyAV; only ``receivers``
needs the SDK and only ``rtp_h264.H264Decoder`` needs PyAV. Nothing here can publish to
the robot: receivers create DDS subscribers and a multicast socket that only reads.
"""
