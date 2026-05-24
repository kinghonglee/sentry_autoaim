#!/usr/bin/env python3
"""
相机自动标定脚本
运行ROS2相机标定工具，并将结果自动更新到camera_info.yaml配置文件

使用方法:
1. 启动相机节点
2. 运行此脚本: python3 camera_calibration_auto.py
3. 移动标定板使X、Y、Size、Skew四个进度条都变绿
4. 点击Calibrate按钮
5. 等待标定完成后自动保存

标定板参数:
- 内角点: 9x6
- 每格边长: 24.5mm (0.0245m)
"""

import os
import subprocess
import re
import yaml
import time
import sys
from pathlib import Path

CALIBRATION_CONFIG = {
    'board_size': '9x6',
    'square_size': 0.0245,
    'camera_name': 'narrow_stereo',
    'image_topic': '/image_raw',
    'camera_info_url': 'package://rm_camera/config/camera_info.yaml',
    'output_yaml': None
}

def find_camera_info_yaml():
    possible_paths = [
        '/home/leishen/ros2_ws/src/rm_camera/config/camera_info.yaml',
        '/home/leishen/ros2_ws/src/rm_bringup/config/camera_info.yaml',
    ]
    
    for path in possible_paths:
        if os.path.exists(path):
            return path
    
    print("[ERROR] 未找到camera_info.yaml文件")
    return None

def run_calibration():
    print("=" * 60)
    print("相机自动标定脚本")
    print("=" * 60)
    print(f"标定板内角点: {CALIBRATION_CONFIG['board_size']}")
    print(f"每格边长: {CALIBRATION_CONFIG['square_size']*1000}mm")
    print(f"图像话题: {CALIBRATION_CONFIG['image_topic']}")
    print("=" * 60)
    print()
    print("[INFO] 请确保:")
    print("  1. 相机节点已启动并发布图像")
    print("  2. 标定板平整无弯曲")
    print("  3. 标定板在相机视野内")
    print()
    print("[INFO] 标定步骤:")
    print("  1. 移动标定板使四个进度条(X, Y, Size, Skew)都变绿")
    print("  2. 点击 'Calibrate' 按钮")
    print("  3. 等待计算完成")
    print("  4. 点击 'Save' 按钮保存结果")
    print("  5. 本脚本将自动更新配置文件")
    print()
    
    input("按Enter键开始标定...")
    
    cmd = [
        'ros2', 'run', 'camera_calibration', 'cameracalibrator',
        '--size', CALIBRATION_CONFIG['board_size'],
        '--square', str(CALIBRATION_CONFIG['square_size']),
        '--camera-name', CALIBRATION_CONFIG['camera_name'],
        '--image-topic', CALIBRATION_CONFIG['image_topic']
    ]
    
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

def parse_calibration_file(ost_file):
    if not os.path.exists(ost_file):
        print(f"[ERROR] 标定文件不存在: {ost_file}")
        return None
    
    with open(ost_file, 'r') as f:
        content = f.read()
    
    camera_info = {}
    
    image_width_match = re.search(r'image_width:\s*(\d+)', content)
    image_height_match = re.search(r'image_height:\s*(\d+)', content)
    camera_name_match = re.search(r'camera_name:\s*(\S+)', content)
    
    camera_matrix_match = re.search(r'camera_matrix:\s*\n\s*rows:\s*(\d+)\s*\n\s*cols:\s*(\d+)\s*\n\s*data:\s*\[([^\]]+)\]', content)
    distortion_match = re.search(r'distortion_coefficients:\s*\n\s*rows:\s*(\d+)\s*\n\s*cols:\s*(\d+)\s*\n\s*data:\s*\[([^\]]+)\]', content)
    
    if camera_matrix_match and distortion_match:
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
            'rows': 3,
            'cols': 3,
            'data': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        }
        camera_info['projection_matrix'] = {
            'rows': 3,
            'cols': 4,
            'data': matrix_data[:8] + [0.0, 0.0, 1.0, 0.0]
        }
        
        return camera_info
    
    return None

def update_camera_info_yaml(camera_info, yaml_path):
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
  data: {camera_info['camera_matrix']['data'][:8] + [0.0, 0.0, 1.0, 0.0]}
"""
    
    with open(yaml_path, 'w') as f:
        f.write(content)
    
    return True

def main():
    yaml_path = find_camera_info_yaml()
    if yaml_path is None:
        print("[ERROR] 请手动指定camera_info.yaml路径")
        return
    
    print(f"[INFO] 将更新配置文件: {yaml_path}")
    print()
    
    success = run_calibration()
    
    if not success:
        print("[INFO] 标定未完成")
        return
    
    ost_file = '/tmp/calibrationdata.tar.gz'
    if os.path.exists(ost_file):
        import tarfile
        with tarfile.open(ost_file, 'r:gz') as tar:
            tar.extractall('/tmp/calibration_result')
        
        for f in os.listdir('/tmp/calibration_result'):
            if f.endswith('.yaml') or f == 'ost.txt':
                ost_path = os.path.join('/tmp/calibration_result', f)
                camera_info = parse_calibration_file(ost_path)
                
                if camera_info:
                    print()
                    print("=" * 60)
                    print("标定结果:")
                    print("=" * 60)
                    print(f"图像尺寸: {camera_info['image_width']} x {camera_info['image_height']}")
                    print(f"fx = {camera_info['camera_matrix']['data'][0]:.6f}")
                    print(f"fy = {camera_info['camera_matrix']['data'][4]:.6f}")
                    print(f"cx = {camera_info['camera_matrix']['data'][2]:.6f}")
                    print(f"cy = {camera_info['camera_matrix']['data'][5]:.6f}")
                    print(f"畸变系数: {camera_info['distortion_coefficients']['data']}")
                    print("=" * 60)
                    
                    confirm = input("\n是否更新配置文件? (y/n): ")
                    if confirm.lower() == 'y':
                        update_camera_info_yaml(camera_info, yaml_path)
                        print(f"[SUCCESS] 配置文件已更新: {yaml_path}")
                        print("[INFO] 请重启相机节点使配置生效")
                    else:
                        print("[INFO] 取消更新")
                break
    else:
        print("[INFO] 未找到标定结果文件")
        print("[INFO] 请在标定工具中点击 'Save' 按钮保存结果")

if __name__ == '__main__':
    main()
