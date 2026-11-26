#!/usr/bin/env python3
"""Record synchronized AprilTag and robot TF poses, then solve eye-to-hand."""

import argparse
from collections import deque
import json
from pathlib import Path
from queue import Empty, Queue
import sys
import threading
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


def transform(rotation, translation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = np.asarray(translation).reshape(3)
    return matrix


def from_tf(message):
    t, q = message.transform.translation, message.transform.rotation
    return transform(Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix(), [t.x, t.y, t.z])


def describe(matrix):
    rotation = Rotation.from_matrix(matrix[:3, :3])
    return dict(xyz_m=matrix[:3, 3].tolist(), quaternion_xyzw=rotation.as_quat().tolist(),
                rpy_rad=rotation.as_euler('xyz').tolist())


def read_samples(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def detect_tag(image, dictionary, parameters, tag_id, corners_3d, info):
    corners, ids, _ = cv2.aruco.detectMarkers(image, dictionary, parameters=parameters)
    if ids is None or tag_id not in ids:
        return None
    pixels = corners[np.flatnonzero(ids.ravel() == tag_id)[0]].reshape(4, 2).astype(float)
    k = np.asarray(info.k).reshape(3, 3)
    d = np.asarray(info.d)
    _, rotations, translations, errors = cv2.solvePnPGeneric(
        corners_3d, pixels, k, d, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not rotations:
        return None
    best = int(np.argmin(errors))
    r, t = cv2.solvePnPRefineLM(corners_3d, pixels, k, d, rotations[best], translations[best])
    projected = cv2.projectPoints(corners_3d, r, t, k, d)[0].reshape(4, 2)
    rms = np.sqrt(np.mean(np.sum((projected - pixels)**2, axis=1)))
    return transform(cv2.Rodrigues(r)[0], t), float(rms)


def collect(args):
    import rclpy
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, CompressedImage
    from tf2_ros import Buffer, TransformException, TransformListener

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    parameters = cv2.aruco.DetectorParameters_create()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    parameters.adaptiveThreshWinSizeMax = 61
    parameters.adaptiveThreshWinSizeStep = 6
    parameters.polygonalApproxAccuracyRate = .06
    h = args.tag_size_mm / 2000
    corners_3d = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])
    frames = dict(base=args.base, end_effector=args.ee, mount=args.mount,
                  camera_link=args.camera_link, optical=args.optical)
    metadata = dict(frames=frames, tag_id=args.tag_id, tag_size_mm=args.tag_size_mm)
    existing = read_samples(args.output) if args.resume else []
    if any(any(row[key] != value for key, value in metadata.items()) for row in existing):
        raise ValueError('续录的坐标系、标签 ID 和尺寸必须与原采样一致')
    commands = Queue()

    def read_commands():
        for line in sys.stdin:
            command = line.strip().lower()
            commands.put(command)
            if command == 'q':
                return
        commands.put('q')

    with args.output.open('a' if args.resume else 'x', encoding='utf-8') as output:
        rclpy.init()
        node = rclpy.create_node('collect_camera_apriltag')
        buffer = Buffer(cache_time=Duration(seconds=5))
        listener = TransformListener(buffer, node)
        pending = deque(maxlen=8)
        info = None
        last_image = 0.
        latest = None
        saved_stamp = existing[-1]['stamp_ns'] if existing else None
        count = len(existing)
        status = '等待相机图像和内参'
        last_report = 0.

        def set_info(message):
            nonlocal info
            info = message

        def on_image(message):
            nonlocal last_image, status
            now = time.monotonic()
            if info is None or now - last_image < .15:
                return
            last_image = now
            if message.header.frame_id != args.optical or info.header.frame_id != args.optical:
                status = f'图像或内参 frame_id 与 {args.optical} 不一致'
                return
            stamp = Time.from_msg(message.header.stamp)
            if not stamp.nanoseconds:
                status = '图像缺少有效时间戳'
                return
            image = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
            if image is None or image.shape != (info.height, info.width) or info.k[0] <= 0:
                status = '图像尺寸与内参不匹配，或内参未标定'
                return
            detection = detect_tag(image, dictionary, parameters, args.tag_id, corners_3d, info)
            if detection is None:
                status = f'等待 tag36h11 ID {args.tag_id}'
                return
            pose, rms = detection
            if pose[2, 3] <= 0 or not np.isfinite(rms) or rms > args.max_reprojection_px:
                status = f'标签姿态质量不足，重投影 RMS={rms:.2f} px'
                return
            pending.append((now, stamp, pose, rms))

        subscriptions = [
            node.create_subscription(CameraInfo, args.info_topic, set_info, qos_profile_sensor_data),
            node.create_subscription(CompressedImage, args.image_topic, on_image, qos_profile_sensor_data),
        ]
        print('标签须刚性固定在选定机械臂末端。停稳后回车记录，q 退出。', flush=True)
        threading.Thread(target=read_commands, daemon=True).start()
        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=.05)
                now = time.monotonic()
                while pending:
                    received, stamp, pose, rms = pending[0]
                    if now - received > args.max_age:
                        pending.popleft()
                        continue
                    try:
                        base_ee = from_tf(buffer.lookup_transform(args.base, args.ee, stamp))
                        base_mount = from_tf(buffer.lookup_transform(args.base, args.mount, stamp))
                    except TransformException as error:
                        status = f'等待图像时刻的末端/相机安装父系 TF：{error}'
                        break
                    try:
                        link_optical = from_tf(buffer.lookup_transform(args.camera_link, args.optical, stamp))
                    except TransformException:
                        link_optical = None
                    latest = (received, dict(**metadata, stamp_ns=stamp.nanoseconds, reprojection_rms_px=rms,
                        base_T_ee=base_ee.tolist(), base_T_mount=base_mount.tolist(),
                        optical_T_tag=pose.tolist(),
                        link_T_optical=None if link_optical is None else link_optical.tolist()))
                    pending.popleft()
                    status = f'可记录，标签 RMS={rms:.2f} px'
                if now - last_report >= 2:
                    print(f'已记录 {count} 组 | {status}', flush=True)
                    last_report = now
                try:
                    command = commands.get_nowait()
                except Empty:
                    continue
                if command == 'q':
                    break
                if command:
                    continue
                if latest is None or now - latest[0] > args.max_age:
                    print('未记录，本次没有新鲜且 TF 已对齐的标签位姿。', flush=True)
                    continue
                sample = latest[1]
                if sample['stamp_ns'] == saved_stamp:
                    print('未记录，请等待新的图像帧。', flush=True)
                    continue
                output.write(json.dumps(sample, allow_nan=False) + '\n')
                output.flush()
                saved_stamp = sample['stamp_ns']
                count += 1
                ee = np.asarray(sample['base_T_ee'])[:3, 3].round(4).tolist()
                tag = np.asarray(sample['optical_T_tag'])[:3, 3].round(4).tolist()
                print(f'已保存第 {count} 组 | 末端 {ee} m | 标签 {tag} m', flush=True)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        print(f'共 {count} 组，保存到 {args.output}', flush=True)


def pose_residuals(estimates, reference):
    translations = estimates[:, :3, 3] - reference[:3, 3]
    rotations = Rotation.from_matrix(reference[:3, :3].T @ estimates[:, :3, :3])
    return dict(translation_mm=(np.linalg.norm(translations, axis=1) * 1000).tolist(),
                rotation_deg=np.degrees(rotations.magnitude()).tolist())


def solve(samples, holdout=0):
    if holdout < 0 or len(samples) - holdout < 3:
        raise ValueError('至少需要 3 组用于求解，另可保留若干组用于验收')
    first = samples[0]
    for sample in samples:
        if any(sample[key] != first[key] for key in ('frames', 'tag_id', 'tag_size_mm')):
            raise ValueError('采样文件混用了不同坐标系、标签 ID 或标签尺寸')
    train_count = len(samples) - holdout
    mount_ee = np.stack([np.linalg.inv(row['base_T_mount']) @ row['base_T_ee'] for row in samples])
    optical_tag = np.array([row['optical_T_tag'] for row in samples])
    # Eye-to-hand: inv(mount_T_ee) @ mount_T_optical @ optical_T_tag is constant.
    gripper_mount = np.linalg.inv(mount_ee[:train_count])
    target_camera = optical_tag[:train_count]
    orientations = mount_ee[:train_count, :3, :3]
    motion = Rotation.from_matrix(orientations[0].T @ orientations).as_rotvec()
    spread = np.linalg.svd(motion, compute_uv=False)
    if spread[1] < 1e-4:
        raise ValueError('末端旋转退化，请绕至少两个不同方向转动后补录')
    r, t = cv2.calibrateHandEye(list(gripper_mount[:, :3, :3]), list(gripper_mount[:, :3, 3]),
                               list(target_camera[:, :3, :3]), list(target_camera[:, :3, 3]),
                               method=cv2.CALIB_HAND_EYE_PARK)
    if not np.isfinite(r).all() or not np.isfinite(t).all() or not np.isclose(np.linalg.det(r), 1.):
        raise ValueError('手眼求解失败，请检查标签固定情况并补录不同方向的样本')
    mount_optical = transform(r, t)
    tags_in_ee = np.linalg.inv(mount_ee) @ mount_optical @ optical_tag
    training = tags_in_ee[:train_count]
    ee_tag = transform(Rotation.from_matrix(training[:, :3, :3]).mean().as_matrix(),
                       np.mean(training[:, :3, 3], axis=0))
    result = dict(frames=first['frames'], sample_count=len(samples), training_count=train_count,
                  rotation_motion_singular_values_deg=np.degrees(spread).tolist(),
                  mount_T_optical=describe(mount_optical), ee_T_tag=describe(ee_tag),
                  training_residuals=pose_residuals(training, ee_tag))
    if holdout:
        result['holdout_residuals'] = pose_residuals(tags_in_ee[train_count:], ee_tag)
    # The driver's optical transform is rigid. It may be in a separate TF tree.
    optical = next((row['link_T_optical'] for row in samples if row['link_T_optical'] is not None), None)
    if optical is not None:
        result['mount_T_camera_link'] = describe(mount_optical @ np.linalg.inv(optical))
    else:
        result['note'] = '未录到 camera_link → optical TF，只输出安装父系到光学系。'
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_subparsers(dest='mode', required=True)
    capture = mode.add_parser('collect', help='回车采集，q 退出')
    capture.add_argument('--output', type=Path, required=True, help='新建 JSONL，避免覆盖旧标定')
    capture.add_argument('--resume', action='store_true', help='在已有 JSONL 后面续录')
    capture.add_argument('--base', default='base_link')
    capture.add_argument('--ee', default='left_arm_ee_link')
    capture.add_argument('--mount', default='HeadRGBD_link')
    capture.add_argument('--camera-link', default='camera_01_link')
    capture.add_argument('--optical', default='camera_01_color_optical_frame')
    capture.add_argument('--image-topic', default='/camera_01/color/image_raw/compressed')
    capture.add_argument('--info-topic', default='/camera_01/color/camera_info')
    capture.add_argument('--tag-id', type=int, default=0)
    capture.add_argument('--tag-size-mm', type=float, default=150.)
    capture.add_argument('--max-reprojection-px', type=float, default=3.)
    capture.add_argument('--max-age', type=float, default=.75)
    calibrate = mode.add_parser('solve', help='离线求解安装外参')
    calibrate.add_argument('samples', type=Path)
    calibrate.add_argument('--holdout', type=int, default=0, help='最后 N 组只用于验收')
    calibrate.add_argument('--output', type=Path, help='另存 JSON')
    args = parser.parse_args()
    try:
        if args.mode == 'collect':
            if not all(np.isfinite(v) and v > 0 for v in
                       (args.tag_size_mm, args.max_reprojection_px, args.max_age)):
                raise ValueError('标签边长、重投影阈值和采样时效必须为有限正数')
            collect(args)
        else:
            samples = read_samples(args.samples)
            result = json.dumps(solve(samples, args.holdout), ensure_ascii=False, indent=2, allow_nan=False)
            if args.output:
                with args.output.open('x', encoding='utf-8') as output:
                    output.write(result + '\n')
            print(result)
    except (ValueError, OSError) as error:
        parser.exit(1, f'标定停止：{error}\n')


if __name__ == '__main__':
    main()
