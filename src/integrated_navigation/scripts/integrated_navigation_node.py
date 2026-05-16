#!/usr/bin/env python3
import time

import rospy
import serial

from integrated_navigation.msg import GPFPD, GTIMU


def nmea_checksum(payload):
    checksum = 0
    for ch in payload:
        checksum ^= ord(ch)
    return checksum


def parse_sentence(line, check_checksum=True):
    if not line.startswith("$"):
        return None

    raw = line.strip()
    body = raw[1:]
    checksum_ok = True
    if "*" in body:
        payload, checksum_text = body.split("*", 1)
        try:
            expected = int(checksum_text[:2], 16)
        except ValueError:
            expected = None
        if check_checksum and expected is not None:
            checksum_ok = (nmea_checksum(payload) == expected)
    else:
        payload = body

    if not checksum_ok:
        return None

    parts = payload.split(",")
    if not parts:
        return None

    sentence = parts[0]
    fields = parts[1:]
    return sentence, fields, raw


def parse_float_list(values):
    parsed = []
    for v in values:
        if v == "":
            continue
        try:
            parsed.append(float(v))
        except ValueError:
            continue
    return parsed


def parse_week_time(fields):
    if len(fields) < 2:
        return None, None, []
    try:
        week = int(float(fields[0]))
    except ValueError:
        week = 0
    try:
        tow = float(fields[1])
    except ValueError:
        tow = 0.0
    rest = parse_float_list(fields[2:])
    return week, tow, rest


def parse_gpfpd(fields):
    # Expect at least 15 fields per protocol
    # fields: GPSWeek, GPSTime, Heading, Pitch, Roll,
    # Latitude, Longitude, Altitude, Ve, Vn, Vu, Baseline, NSV1, NSV2, Status
    # Return tuple of typed values, filling defaults on parse errors
    def f(i, default=0.0):
        try:
            return float(fields[i])
        except Exception:
            return default

    def ui8(i):
        try:
            return int(float(fields[i])) & 0xFF
        except Exception:
            return 0

    week = 0
    try:
        week = int(float(fields[0]))
    except Exception:
        week = 0
    tow = 0.0
    try:
        tow = float(fields[1])
    except Exception:
        tow = 0.0

    heading = f(2, 0.0)
    pitch = f(3, 0.0)
    roll = f(4, 0.0)
    latitude = f(5, 0.0)
    longitude = f(6, 0.0)
    altitude = f(7, 0.0)
    ve = f(8, 0.0)
    vn = f(9, 0.0)
    vu = f(10, 0.0)
    baseline = f(11, 0.0)
    nsv1 = ui8(12)
    nsv2 = ui8(13)
    status = ""
    try:
        status = str(fields[14])
    except Exception:
        status = ""

    return (week, tow, heading, pitch, roll, latitude, longitude, altitude,
            ve, vn, vu, baseline, nsv1, nsv2, status)


def open_serial(port, baud):
    return serial.Serial(port=port, baudrate=baud, timeout=1)


def resolve_port(port_param):
    if port_param and port_param != "auto":
        return [port_param]
    return ["/dev/ttyACM0", "/dev/ttyACM1"]


def gps_time_to_ros(week, tow):
    if week is None or tow is None:
        return rospy.Time.now()
    gps_epoch_unix = 315964800
    unix_time = gps_epoch_unix + (week * 604800) + tow - 18
    if unix_time < 0:
        return rospy.Time.now()
    return rospy.Time.from_sec(unix_time)


def main():
    rospy.init_node("integrated_navigation_node")

    port_param = rospy.get_param("~port", "auto")
    baud = int(rospy.get_param("~baud", 115200))
    check_checksum = bool(rospy.get_param("~check_checksum", True))
    frame_id_gps = rospy.get_param("~frame_id_gps", "gps_link")
    frame_id_imu = rospy.get_param("~frame_id_imu", "imu_link")
    topic_gpfpd = rospy.get_param("~topic_gpfpd", "/GPFPD")
    topic_gtimu = rospy.get_param("~topic_gtimu", "/GTIMU")
    reconnect_interval = float(rospy.get_param("~reconnect_interval", 1.0))

    pub_gpfpd = rospy.Publisher(topic_gpfpd, GPFPD, queue_size=50)
    pub_gtimu = rospy.Publisher(topic_gtimu, GTIMU, queue_size=50)

    ports = resolve_port(port_param)
    ser = None

    while not rospy.is_shutdown():
        if ser is None or not ser.is_open:
            for p in ports:
                try:
                    ser = open_serial(p, baud)
                    rospy.loginfo("Connected to %s at %d", p, baud)
                    break
                except serial.SerialException:
                    ser = None
                    continue
            if ser is None:
                rospy.logwarn("No serial port available, retrying...")
                time.sleep(reconnect_interval)
                continue

        try:
            line = ser.readline().decode("ascii", errors="ignore").strip()
        except serial.SerialException:
            rospy.logwarn("Serial error, reconnecting...")
            try:
                ser.close()
            except Exception:
                pass
            ser = None
            time.sleep(reconnect_interval)
            continue

        if not line:
            continue

        parsed = parse_sentence(line, check_checksum=check_checksum)
        if not parsed:
            continue

        sentence, fields, raw = parsed
        if sentence == "GPFPD":
            parsed = parse_gpfpd(fields)
            (week, tow, heading, pitch, roll, latitude, longitude, altitude,
             ve, vn, vu, baseline, nsv1, nsv2, status) = parsed
            msg = GPFPD()
            msg.header.stamp = gps_time_to_ros(week, tow)
            msg.header.frame_id = frame_id_gps
            msg.gps_week = week
            msg.gps_time = tow
            msg.heading = heading
            msg.pitch = pitch
            msg.roll = roll
            msg.latitude = latitude
            msg.longitude = longitude
            msg.altitude = altitude
            msg.ve = ve
            msg.vn = vn
            msg.vu = vu
            msg.baseline = baseline
            msg.nsv1 = nsv1
            msg.nsv2 = nsv2
            msg.status = status
            pub_gpfpd.publish(msg)
        elif sentence == "GTIMU":
            # Parse GTIMU fields per protocol:
            # GPSWeek, GPSTime, GyroX, GyroY, GyroZ, AccX, AccY, AccZ, Tpr
            week = 0
            try:
                week = int(float(fields[0]))
            except Exception:
                week = 0
            tow = 0.0
            try:
                tow = float(fields[1])
            except Exception:
                tow = 0.0
            def f(i, default=0.0):
                try:
                    return float(fields[i])
                except Exception:
                    return default

            gyro_x = f(2)
            gyro_y = f(3)
            gyro_z = f(4)
            acc_x = f(5)
            acc_y = f(6)
            acc_z = f(7)
            temperature = f(8)

            msg = GTIMU()
            msg.header.stamp = gps_time_to_ros(week, tow)
            msg.header.frame_id = frame_id_imu
            msg.gps_week = week
            msg.gps_time = tow
            msg.gyro_x = gyro_x
            msg.gyro_y = gyro_y
            msg.gyro_z = gyro_z
            msg.acc_x = acc_x
            msg.acc_y = acc_y
            msg.acc_z = acc_z
            msg.temperature = temperature
            pub_gtimu.publish(msg)


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
