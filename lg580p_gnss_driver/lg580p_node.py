"""ROS2 node for the Quectel LG580P dual-antenna RTK GNSS receiver.

Unlike the u-blox setup (ublox_gnss_driver: separate rtk_rover_node +
moving_base_node on two receivers/serial ports), the LG580P is a single
module with two antenna inputs (ANT1 = position reference, ANT2 = heading
baseline) that reports both position and heading over one serial link. This
node therefore combines what rtk_rover_node and moving_base_node did into a
single process:

- Reads NMEA GGA/GST (standard) and PQTMPVT/PQTMTAR (Quectel-proprietary)
  sentences from the serial port (see nmea_parser.py for field references).
- Caches the latest position (PQTMPVT), RTK quality (GGA<Quality>), and
  error estimate (GST) and, on each PQTMTAR (heading) update, combines them
  into a single bme_common_msgs/GnssSolution -- the same receiver-independent
  message ublox_gnss_driver's moving_base_node publishes, so look_ahead_control
  and mavlink_ros2_bridge require no changes.
- Applies the same gnss_ofs_fwd/left/up/yaw antenna-to-vehicle lever-arm
  correction, loaded from/synced with mavlink_bridge's persisted QGC
  parameters, as moving_base_node does.
- Subscribes to /ntrip_rtcm and writes RTCM bytes to the serial port so the
  existing ntrip_client (unmodified) can supply RTK corrections, and
  republishes GGA verbatim on /gngga for the NTRIP VRS position feedback
  loop ntrip_client already implements.

Note: PQTMPVT/PQTMTAR output is not necessarily enabled by the module's
factory-default UART configuration. As with the u-blox receivers (whose
message rates are configured once via u-center, outside of this driver),
the LG580P must be configured (e.g. via $PQTMCFGMSGRATE, see spec chapter
2.3.15) to stream PQTMPVT and PQTMTAR before this node can produce a
GnssSolution.
"""

from __future__ import annotations

import math
import os
import threading
import time

from bme_common_msgs.msg import GnssSolution
from lg580p_gnss_driver.nmea_parser import (
    GgaSentence,
    GstSentence,
    parse_gga,
    parse_gst,
    parse_pqtmpvt,
    parse_pqtmtar,
    PqtmPvt,
    read_nmea_line,
    sentence_fields,
)
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterEvent
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
import serial
from std_msgs.msg import String, UInt8MultiArray

# Default USB-C (CH342 UART1) serial connection. Override via the 'port'
# parameter -- prefer a /dev/serial/by-id/... path on real hardware.
DEFAULT_PORT = '/dev/ttyUSB0'
DEFAULT_BAUDRATE = 460800
DEFAULT_FRAME_ID = 'lg580p_link'


def quaternion_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    """Convert yaw angle (rad) to quaternion (x, y, z, w).

    Assumes roll=0, pitch=0.
    """
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class Lg580pNode(Node):
    """ROS2 node that reads position + heading from a Quectel LG580P receiver."""

    def __init__(self) -> None:
        super().__init__('lg580p_node')

        # Parameters
        self.declare_parameter('port', DEFAULT_PORT)
        self.declare_parameter('baudrate', DEFAULT_BAUDRATE)
        self.declare_parameter('frame_id', DEFAULT_FRAME_ID)
        self.declare_parameter('gnss_ofs_fwd', 0.0)
        self.declare_parameter('gnss_ofs_left', 0.0)
        self.declare_parameter('gnss_ofs_up', 0.0)
        self.declare_parameter('gnss_ofs_yaw', 0.0)

        self._port: str = self.get_parameter('port').value
        self._baudrate: int = int(self.get_parameter('baudrate').value)
        self._frame_id: str = self.get_parameter('frame_id').value

        # Load saved QGC parameters before publishing corrected GNSS data.
        self._load_bridge_params()

        # Publishers
        self._pub_gnss_solution = self.create_publisher(GnssSolution, '/gnss/solution', 10)
        self._pub_gnss_odom = self.create_publisher(Odometry, 'gnss_odom', 10)
        self._pub_heading_imu = self.create_publisher(Imu, 'heading_imu', 10)
        self._pub_navsatfix = self.create_publisher(NavSatFix, 'navsatfix', 10)
        self._pub_gngga = self.create_publisher(String, 'gngga', 10)

        # Subscribers
        self.create_subscription(
            UInt8MultiArray, 'ntrip_rtcm', self._rtcm_callback, 10)
        self.create_subscription(
            ParameterEvent, '/parameter_events',
            self._param_event_callback, QoSProfile(depth=10))

        # Cached state from the most recent GGA / GST / PQTMPVT sentences.
        # PQTMTAR (heading) triggers the combined GnssSolution publish.
        self._cached_gga: GgaSentence | None = None
        self._cached_gst: GstSentence | None = None
        self._cached_pvt: PqtmPvt | None = None

        # UTM converter (lazy-init)
        self._utm_proj = None
        self._utm_zone: int = 0

        # Serial port
        self._ser: serial.Serial | None = None
        self._serial_lock = threading.Lock()

        # Start serial reading thread
        self._thread = threading.Thread(target=self._serial_loop, daemon=True)
        self._thread.start()

        self.get_logger().info(
            f'lg580p_node started: port={self._port}, '
            f'baudrate={self._baudrate}, frame_id={self._frame_id}')

    # ---- Serial connection management ----

    def _connect_serial(self) -> None:
        """Open (or reopen) the serial port."""
        try:
            self._ser = serial.Serial(
                port=self._port,
                baudrate=self._baudrate,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                bytesize=serial.EIGHTBITS,
                timeout=1.0,
            )
            self.get_logger().info(f'Serial port opened: {self._port}')
        except serial.SerialException as e:
            self.get_logger().error(f'Failed to open serial port: {e}')
            self._ser = None

    def _serial_loop(self) -> None:
        """Run the main serial reading loop (in a dedicated thread).

        The LG580P streams plain NMEA/PQTM ASCII sentences (no binary
        framing mixed in like UBX), so we only need to watch for '$'.
        """
        while rclpy.ok():
            try:
                if self._ser is None or not self._ser.is_open:
                    self._connect_serial()
                    if self._ser is None:
                        time.sleep(2.0)
                        continue

                byte = self._ser.read(1)
                if not byte:
                    continue  # timeout

                if byte == b'$':
                    sentence = read_nmea_line(self._ser)
                    if sentence:
                        self._process_sentence(sentence)

            except serial.SerialException as e:
                self.get_logger().error(f'Serial error: {e}. Reconnecting...')
                if self._ser is not None:
                    try:
                        self._ser.close()
                    except Exception:
                        pass
                self._ser = None
                time.sleep(2.0)
            except Exception as e:
                self.get_logger().error(f'Unexpected error in serial loop: {e}')
                time.sleep(0.1)

    # ---- Sentence dispatch ----

    def _process_sentence(self, sentence: str) -> None:
        """Dispatch a checksum-validated sentence to its handler."""
        formatter, fields = sentence_fields(sentence)

        if formatter.endswith('GGA'):
            self._handle_gga(fields, sentence)
        elif formatter.endswith('GST'):
            self._handle_gst(fields)
        elif formatter == 'PQTMPVT':
            self._handle_pqtmpvt(fields)
        elif formatter == 'PQTMTAR':
            self._handle_pqtmtar(fields)

    def _handle_gga(self, fields: list[str], raw_sentence: str) -> None:
        """Cache RTK quality/num_sv and forward the sentence to /gngga.

        Republishing GGA verbatim feeds ntrip_client's GGA position
        feedback loop -- no change needed on the ntrip_client side.
        """
        msg = String()
        msg.data = raw_sentence
        self._pub_gngga.publish(msg)

        gga = parse_gga(fields)
        if gga is not None:
            self._cached_gga = gga

    def _handle_gst(self, fields: list[str]) -> None:
        """Cache the latest horizontal/vertical error estimate."""
        gst = parse_gst(fields)
        if gst is not None:
            self._cached_gst = gst

    def _handle_pqtmpvt(self, fields: list[str]) -> None:
        """Cache the latest position/velocity solution."""
        pvt = parse_pqtmpvt(fields)
        if pvt is not None:
            self._cached_pvt = pvt

    def _handle_pqtmtar(self, fields: list[str]) -> None:
        """Combine cached position with the new heading and publish."""
        tar = parse_pqtmtar(fields)
        if tar is None or tar.heading_deg is None:
            return

        pvt = self._cached_pvt
        if pvt is None or pvt.latitude_deg is None or pvt.longitude_deg is None:
            return  # no position yet; cannot build a GnssSolution

        now = self.get_clock().now().to_msg()

        # PQTMTAR<Heading> is a true (compass) heading, 0..360 deg clockwise
        # from north (same convention as u-blox's derived qgc_heading).
        # Convert to the repo's ENU yaw convention (East=0, CCW positive)
        # before applying the vehicle yaw offset.
        baseline_yaw_rad = math.radians(90.0 - tar.heading_deg)
        baseline_yaw_rad = math.atan2(
            math.sin(baseline_yaw_rad), math.cos(baseline_yaw_rad))
        vehicle_yaw_rad = self._apply_yaw_offset(baseline_yaw_rad)

        qx, qy, qz, qw = quaternion_from_yaw(vehicle_yaw_rad)

        # Publish Imu (heading as orientation quaternion)
        imu_msg = Imu()
        imu_msg.header.stamp = now
        imu_msg.header.frame_id = self._frame_id
        imu_msg.orientation.x = qx
        imu_msg.orientation.y = qy
        imu_msg.orientation.z = qz
        imu_msg.orientation.w = qw
        # Set covariance to -1 to indicate gyro/accel are not available
        imu_msg.angular_velocity_covariance[0] = -1.0
        imu_msg.linear_acceleration_covariance[0] = -1.0
        self._pub_heading_imu.publish(imu_msg)

        gga = self._cached_gga
        gst = self._cached_gst

        position_rtk_status = gga.fix_status if gga is not None else 0
        if pvt.num_sv is not None:
            num_sv = pvt.num_sv
        elif gga is not None and gga.num_sat_used is not None:
            num_sv = gga.num_sat_used
        else:
            num_sv = 0

        # Height above ellipsoid = MSL altitude + geoid separation
        if pvt.altitude_m is not None and pvt.geoid_sep_m is not None:
            height_m = pvt.altitude_m + pvt.geoid_sep_m
        elif pvt.altitude_m is not None:
            height_m = pvt.altitude_m
        else:
            height_m = 0.0

        # GST gives 1-sigma lat/lon/alt error [m]; GnssSolution wants
        # combined horizontal/vertical accuracy in mm (same units as
        # UBX-NAV-HPPOSLLH's h_acc/v_acc).
        if gst is not None and gst.lat_d_m is not None and gst.lon_d_m is not None:
            h_acc_mm = round(math.hypot(gst.lat_d_m, gst.lon_d_m) * 1000.0)
        else:
            h_acc_mm = 0
        if gst is not None and gst.alt_d_m is not None:
            v_acc_mm = round(gst.alt_d_m * 1000.0)
        else:
            v_acc_mm = 0

        easting, northing = self._to_utm(pvt.latitude_deg, pvt.longitude_deg)
        corrected_easting, corrected_northing, corrected_height = (
            self._apply_position_offset(easting, northing, height_m, vehicle_yaw_rad))
        corrected_lon, corrected_lat = self._to_ll(corrected_easting, corrected_northing)

        # Publish integrated GnssSolution (position + heading)
        gnss_msg = GnssSolution()
        gnss_msg.header.stamp = now
        gnss_msg.header.frame_id = self._frame_id
        gnss_msg.itow = pvt.tow_ms if pvt.tow_ms is not None else 0
        gnss_msg.num_sv = num_sv
        gnss_msg.position_rtk_status = position_rtk_status
        gnss_msg.longitude = corrected_lon
        gnss_msg.latitude = corrected_lat
        gnss_msg.utm_easting = corrected_easting
        gnss_msg.utm_northing = corrected_northing
        gnss_msg.height = corrected_height
        gnss_msg.h_acc = h_acc_mm
        gnss_msg.v_acc = v_acc_mm
        gnss_msg.heading_deg = math.degrees(vehicle_yaw_rad)
        gnss_msg.heading_rtk_status = tar.fix_status
        self._pub_gnss_solution.publish(gnss_msg)

        # Publish Odometry (UTM position + heading)
        odom_msg = Odometry()
        odom_msg.header.stamp = now
        odom_msg.header.frame_id = self._frame_id
        odom_msg.pose.pose.position.x = corrected_easting
        odom_msg.pose.pose.position.y = corrected_northing
        odom_msg.pose.pose.position.z = corrected_height
        odom_msg.pose.pose.orientation.x = qx
        odom_msg.pose.pose.orientation.y = qy
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw
        self._pub_gnss_odom.publish(odom_msg)

        # Publish NavSatFix
        navsat_msg = NavSatFix()
        navsat_msg.header.stamp = now
        navsat_msg.header.frame_id = self._frame_id
        navsat_msg.status.status = position_rtk_status
        navsat_msg.status.service = NavSatStatus.SERVICE_GPS
        navsat_msg.latitude = corrected_lat
        navsat_msg.longitude = corrected_lon
        navsat_msg.altitude = corrected_height
        navsat_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        h_acc_m = h_acc_mm * 1e-3
        v_acc_m = v_acc_mm * 1e-3
        navsat_msg.position_covariance = [
            (h_acc_m * h_acc_m) / 2.0, 0.0, 0.0,
            0.0, (h_acc_m * h_acc_m) / 2.0, 0.0,
            0.0, 0.0, (v_acc_m * v_acc_m),
        ]
        self._pub_navsatfix.publish(navsat_msg)

    # ---- RTCM callback ----

    def _rtcm_callback(self, msg: UInt8MultiArray) -> None:
        """Write received RTCM data to the serial port."""
        if self._ser is not None and self._ser.is_open:
            try:
                with self._serial_lock:
                    self._ser.write(bytes(msg.data))
            except serial.SerialException as e:
                self.get_logger().warn(f'Failed to write RTCM to serial: {e}')

    # ---- QGC parameter synchronization ----

    def _load_bridge_params(self) -> None:
        """Load saved QGC parameters from mavlink_bridge's persistence file."""
        from rclpy.parameter import Parameter
        path = os.path.expanduser('~/.ros/mavlink_bridge_params.yaml')
        if not os.path.exists(path):
            return
        try:
            with open(path) as f:
                for line in f:
                    line = line.strip()
                    if not line or ':' not in line:
                        continue
                    key, val_str = line.split(':', 1)
                    key = key.strip()
                    val_str = val_str.strip()
                    if self.has_parameter(key):
                        self.set_parameters([Parameter(
                            key, Parameter.Type.DOUBLE, float(val_str))])
                        self.get_logger().info(
                            f'param load: {key}={float(val_str)}')
        except Exception as e:
            self.get_logger().warn(f'Failed to load bridge params: {e}')

    def _param_event_callback(self, msg: ParameterEvent) -> None:
        """Sync QGC parameter changes from mavlink_bridge_node."""
        if msg.node != '/mavlink_bridge_node':
            return
        from rclpy.parameter import Parameter
        for param in msg.changed_parameters:
            if self.has_parameter(param.name):
                try:
                    self.set_parameters([Parameter(
                        param.name, Parameter.Type.DOUBLE,
                        param.value.double_value)])
                    self.get_logger().info(
                        f'param sync: {param.name}={param.value.double_value}')
                except Exception:
                    pass

    def _get_double_param(self, name: str) -> float:
        return self.get_parameter(name).get_parameter_value().double_value

    # ---- GNSS offset correction ----

    def _apply_yaw_offset(self, baseline_yaw_rad: float) -> float:
        """Convert antenna baseline yaw to vehicle yaw."""
        yaw = baseline_yaw_rad + math.radians(
            self._get_double_param('gnss_ofs_yaw'))
        return math.atan2(math.sin(yaw), math.cos(yaw))

    def _apply_position_offset(
            self, easting: float, northing: float, height: float,
            vehicle_yaw_rad: float) -> tuple[float, float, float]:
        """Apply body-frame GNSS lever-arm offset to the antenna position."""
        forward = self._get_double_param('gnss_ofs_fwd')
        left = self._get_double_param('gnss_ofs_left')
        up = self._get_double_param('gnss_ofs_up')

        east_offset = (
            forward * math.cos(vehicle_yaw_rad)
            - left * math.sin(vehicle_yaw_rad))
        north_offset = (
            forward * math.sin(vehicle_yaw_rad)
            + left * math.cos(vehicle_yaw_rad))

        return easting + east_offset, northing + north_offset, height + up

    # ---- UTM conversion ----

    def _to_utm(self, lat: float, lon: float) -> tuple[float, float]:
        """Convert latitude/longitude (degrees) to UTM easting/northing (meters)."""
        try:
            from pyproj import Proj
        except ImportError:
            self.get_logger().error(
                'pyproj is not available. Activate the venv: '
                'source ros2_ws/.venv/bin/activate')
            return 0.0, 0.0

        zone = int((lon + 180.0) / 6.0) + 1
        if zone != self._utm_zone or self._utm_proj is None:
            self._utm_zone = zone
            self._utm_proj = Proj(proj='utm', zone=zone, ellps='WGS84')

        easting, northing = self._utm_proj(lon, lat)
        return easting, northing

    def _to_ll(self, easting: float, northing: float) -> tuple[float, float]:
        """Convert UTM easting/northing to longitude/latitude degrees."""
        if self._utm_proj is None:
            return 0.0, 0.0
        lon, lat = self._utm_proj(easting, northing, inverse=True)
        return lon, lat

    # ---- Cleanup ----

    def destroy_node(self) -> None:
        if self._ser is not None and self._ser.is_open:
            self._ser.close()
            self.get_logger().info('Serial port closed')
        super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Lg580pNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
