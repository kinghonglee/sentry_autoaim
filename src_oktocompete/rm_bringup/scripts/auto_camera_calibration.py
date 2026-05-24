#!/usr/bin/env python3
"""
相机自动标定脚本
功能：
1. 启动ROS2相机标定工具
2. 标定完成后自动解析结果
3. 更新camera_info.yaml配置文件
"""

import os
import re
import subprocess
import sys
import tarfile
import shutil

CALIBRATION_CONFIG = {
    'board_size': '9x6',
    'square_size': 0.0245,
    'image_topic': '/image_raw',
}

CAMERA_INFO_PATHS = [
    '/home/leishen/ros2_ws/src/rm_camera/config/camera_info.yaml',
    '/home/leishen/ros2_ws/src/rm_bringup/config/camera_info.yaml',
]


def find_camera_info_yaml():
    for path in CAMERA_INFO_PATHS:
        if os.path.exists(path):
            return path
    return None


def backup_yaml(yaml_path):
    backup_path = yaml_path + '.backup'
    if os.path.exists(yaml_path):
        shutil.copy2(yaml_path, backup_path)
        print(f"[INFO] 已备份原配置文件到: {backup_path}")
    return backup_path


def run_calibration():
    print("=" * 60)
    print("        海康威视相机自动标定脚本")
    print("=" * 60)
    print(f"  标定板内角点: {CALIBRATION_CONFIG['board_size']}")
    print(f"  每格边长: {CALIBRATION_CONFIG['square_size']*1000}mm")
    print(f"  图像话题: {CALIBRATION_CONFIG['image_topic']}")
    print("=" * 60)
    print()
    print("[INFO] 请确保:")
    print("  1. 相机节点已启动并发布图像话题 /image_raw")
    print("  2. 标定板平整无弯曲")
    print("  3. 标定板在相机视野内，光照充足")
    print()
    print("[INFO] 标定操作步骤:")
    print("  1. 移动标定板，使四个进度条(X, Y, Size, Skew)都变绿")
    print("  2. 进度条变绿后，点击 'Calibrate' 按钮")
    print("  3. 等待计算完成（可能需要几秒）")
    print("  4. 计算完成后，点击 'Save' 按钮保存结果")
    print("  5. 点击 'Commit' 提交结果（脚本会自动处理）")
    print()
    
    try:
        input("按 Enter 键开始标定... (Ctrl+C 取消)")
    except KeyboardInterrupt:
        print("\n[INFO] 用户取消标定")
        return False
    
    cmd = [
        'ros2', 'run', 'camera_calibration', 'cameracalibrator',
        '--size', CALIBRATION_CONFIG['board_size'],
        '--square', str(CALIBRATION_CONFIG['square_size']),
        '--no-service-check',
        '/image:=' + CALIBRATION_CONFIG['image_topic']
    ]
    
    print()
    print(f"[INFO] 运行命令: {' '.join(cmd)}")
    print()
    
    try:
        subprocess.run(cmd, check=True)
    except subprocess.CalledProcessError as e:
        print(f"[ERROR] 标定失败: {e}")
        return False
    except KeyboardInterrupt:
        print("\n[INFO] 用户中断标定")
        return False
    
    return True


def parse_ost_file(ost_path):
    if not os.path.exists(ost_path):
        return None
    
    with open(ost_path, 'r') as f:
        content = f.read()
    
    camera_info = {}
    
    image_width_match = re.search(r'image_width:\s*(\d+)', content)
    image_height_match = re.search(r'image_height:\s*(\d+)', content)
    camera_name_match = re.search(r'camera_name:\s*(\S+)', content)
    
    camera_matrix_match = re.search(
        r'camera_matrix:\s*\n\s*rows:\s*(\d+)\s*\n\s*cols:\s*(\d+)\s*\n\s*data:\s*\[([^\]]+)\]',
        content
    )
    distortion_match = re.search(
        r'distortion_coefficients:\s*\n\s*rows:\s*(\d+)\s*\n\s*cols:\s*(\d+)\s*\n\s*data:\s*\[([^\]]+)\]',
        content
    )
    
    if not camera_matrix_match or not distortion_match:
        return None
    
    camera_info['image_width'] = int(image_width_match.group(1)) if image_width_match else 640
    camera_info['image_height'] = int(image_height_match.group(1)) if image_height_match else 480
    camera_info['camera_name'] = camera_name_match.group(1) if camera_name_match else 'narrow_stereo'
    
    matrix_data = [float(x.strip()) for x in camera_matrix_match.group(3).split(',')]
    camera_info['camera_matrix'] = {
        'rows': int(camera_matrix_match.group(1)),
        'cols': int(camera_matrix_match.group(2)),
        'data': matrix_data
    }
    
    dist_data = [float(x.strip()) for x in distortion_match.group(3).split(',')]
    camera_info['distortion_coefficients'] = {
        'rows': int(distortion_match.group(1)),
        'cols': int(distortion_match.group(2)),
        'data': dist_data
    }
    
    camera_info['distortion_model'] = 'plumb_bob'
    camera_info['rectification_matrix'] = {
        'rows': 3, 'cols': 3,
        'data': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    }
    
    fx = matrix_data[0]
    fy = matrix_data[4]
    cx = matrix_data[2]
    cy = matrix_data[5]
    camera_info['projection_matrix'] = {
        'rows': 3, 'cols': 4,
        'data': [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    }
    
    return camera_info


def generate_yaml_content(camera_info):
    content = f"""image_width: {camera_info['image_width']}
image_height: {camera_info['image_height']}
camera_name: {camera_info['camera_name']}
frame_id: camera_optical_frame
camera_matrix:
  rows: {camera_info['camera_matrix']['rows']}
  cols: {camera_info['camera_matrix']['cols']}
  data: {camera_info['camera_matrix']['data']}
distortion_model: {camera_info['distortion_model']}
distortion_coefficients:
  rows: {camera_info['distortion_coefficients']['rows']}
  cols: {camera_info['distortion_coefficients']['cols']}
  data: {camera_info['distortion_coefficients']['data']}
rectification_matrix:
  rows: 3
  cols: 3
  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
projection_matrix:
  rows: 3
  cols: 4
  data: {camera_info['projection_matrix']['data']}
"""
    return content


def update_camera_info_yaml(camera_info, yaml_path):
    content = generate_yaml_content(camera_info)
    
    with open(yaml_path, 'w') as f:
        f.write(content)
    
    return True


def find_calibration_result():
    possible_locations = [
        '/tmp/calibrationdata.tar.gz',
        os.path.expanduser('~/calibrationdata.tar.gz'),
    ]
    
    for loc in possible_locations:
        if os.path.exists(loc):
            return loc
    
    return None


def extract_and_parse_calibration(tar_path):
    extract_dir = '/tmp/calibration_result'
    
    if os.path.exists(extract_dir):
        shutil.rmtree(extract_dir)
    os.makedirs(extract_dir)
    
    with tarfile.open(tar_path, 'r:gz') as tar:
        tar.extractall(extract_dir)
    
    print(f"[INFO] 解压标定结果到: {extract_dir}")
    
    for filename in os.listdir(extract_dir):
        if filename.endswith('.yaml') or filename == 'ost.txt' or filename == 'ost.yaml':
            ost_path = os.path.join(extract_dir, filename)
            print(f"[INFO] 找到标定文件: {ost_path}")
            
            camera_info = parse_ost_file(ost_path)
            if camera_info:
                return camera_info
    
    return None


def main():
    print()
    
    yaml_path = find_camera_info_yaml()
    if yaml_path is None:
        print("[ERROR] 未找到 camera_info.yaml 文件")
        print("[INFO] 请检查以下路径是否存在:")
        for path in CAMERA_INFO_PATHS:
            print(f"  - {path}")
        return 1
    
    print(f"[INFO] 目标配置文件: {yaml_path}")
    print()
    
    success = run_calibration()
    
    if not success:
        print()
        print("[INFO] 标定未完成或被取消")
        return 1
    
    print()
    print("[INFO] 正在查找标定结果文件...")
    
    tar_path = find_calibration_result()
    if tar_path is None:
        print("[ERROR] 未找到标定结果文件 calibrationdata.tar.gz")
        print("[INFO] 请确保在标定工具中点击了 'Save' 按钮")
        return 1
    
    print(f"[INFO] 找到标定结果: {tar_path}")
    
    camera_info = extract_and_parse_calibration(tar_path)
    
    if camera_info is None:
        print("[ERROR] 无法解析标定结果")
        return 1
    
    print()
    print("=" * 60)
    print("        标定结果")
    print("=" * 60)
    print(f"  图像尺寸: {camera_info['image_width']} x {camera_info['image_height']}")
    print(f"  fx (焦距X): {camera_info['camera_matrix']['data'][0]:.6f}")
    print(f"  fy (焦距Y): {camera_info['camera_matrix']['data'][4]:.6f}")
    print(f"  cx (光心X): {camera_info['camera_matrix']['data'][2]:.6f}")
    print(f"  cy (光心Y): {camera_info['camera_matrix']['data'][5]:.6f}")
    print()
    print(f"  畸变系数: {camera_info['distortion_coefficients']['data']}")
    print("=" * 60)
    print()
    
    backup_yaml(yaml_path)
    
    if update_camera_info_yaml(camera_info, yaml_path):
        print(f"[SUCCESS] 已更新配置文件: {yaml_path}")
        print()
        print("[INFO] 下一步:")
        print("  1. 重启相机节点使新参数生效")
        print("  2. 测试PnP解算距离是否准确")
        return 0
    else:
        print("[ERROR] 更新配置文件失败")
        return 1


if __name__ == '__main__':
    sys.exit(main())
