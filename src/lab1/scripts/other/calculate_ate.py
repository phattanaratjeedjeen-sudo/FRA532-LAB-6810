#!/usr/bin/env python3

import pandas as pd
import numpy as np
import os

# Setup directories
script_dir = os.path.dirname(os.path.abspath(__file__))
workspace_dir = os.path.join(script_dir, '..', '..', '..', '..')
result_dir = os.path.join(workspace_dir, 'result')

# Define sequences
sequences = ['s00_all.csv', 's01_all.csv', 's02_all.csv']

# Define methods to evaluate (SLAM is the reference)
methods = [
    {
        'name': 'Wheel Odometry',
        'x': '/wheel/odom/pose/pose/position/x',
        'y': '/wheel/odom/pose/pose/position/y',
        'time': '/wheel/odom/header/header/stamp',
        'qz': '/wheel/odom/pose/pose/orientation/z',
        'qw': '/wheel/odom/pose/pose/orientation/w'
    },
    {
        'name': 'EKF Odometry',
        'x': '/ekf/odom/pose/pose/position/x',
        'y': '/ekf/odom/pose/pose/position/y',
        'time': '/ekf/odom/header/header/stamp',
        'qz': '/ekf/odom/pose/pose/orientation/z',
        'qw': '/ekf/odom/pose/pose/orientation/w'
    },
    {
        'name': 'ICP Odometry',
        'x': '/icp/odom/pose/pose/position/x',
        'y': '/icp/odom/pose/pose/position/y',
        'time': '/icp/odom/header/header/stamp',
        'qz': '/icp/odom/pose/pose/orientation/z',
        'qw': '/icp/odom/pose/pose/orientation/w'
    }
]

# Reference method (SLAM)
reference = {
    'name': 'SLAM',
    'x': '/pose/pose/pose/position/x',
    'y': '/pose/pose/pose/position/y',
    'time': '/pose/header/stamp/sec',  # Using SLAM message timestamp
    'qz': '/pose/pose/pose/orientation/z',
    'qw': '/pose/pose/pose/orientation/w'
}

def calculate_ate(est_data, ref_data, time_threshold=1.0):
    """
    Calculate Absolute Trajectory Error (ATE) using TIME-BASED alignment.
    Iterates over sparse reference (SLAM) data to avoid many-to-one matching bias.
    
    Args:
        est_data: DataFrame with columns ['time', 'x', 'y'] for estimated trajectory
        ref_data: DataFrame with columns ['time', 'x', 'y'] for reference trajectory
        time_threshold: Maximum time difference (seconds) to consider a valid match
    
    Returns:
        ate_rmse, ate_mean, ate_std, ate_max, num_samples
    """
    if len(est_data) == 0 or len(ref_data) == 0:
        return None, None, None, None, 0
    
    errors = []
    matched_samples = 0
    
    # For each reference pose, find the temporally closest estimated pose
    # This avoids many-to-one mapping that inflates error
    for _, ref_row in ref_data.iterrows():
        ref_time = ref_row['time']
        
        # Find estimated pose with closest timestamp
        time_diffs = np.abs(est_data['time'].values - ref_time)
        nearest_idx = np.argmin(time_diffs)
        min_time_diff = time_diffs[nearest_idx]
        
        # Only use if within time threshold
        if min_time_diff <= time_threshold:
            est_row = est_data.iloc[nearest_idx]
            dx = est_row['x'] - ref_row['x']
            dy = est_row['y'] - ref_row['y']
            errors.append(np.sqrt(dx**2 + dy**2))
            matched_samples += 1
    
    if len(errors) == 0:
        return None, None, None, None, 0
    
    errors = np.array(errors)
    
    # Calculate statistics
    ate_rmse = np.sqrt(np.mean(errors**2))
    ate_mean = np.mean(errors)
    ate_std = np.std(errors)
    ate_max = np.max(errors)
    
    return ate_rmse, ate_mean, ate_std, ate_max, matched_samples

def quaternion_to_yaw(qz, qw):
    """Convert quaternion to yaw angle (rotation around z-axis)"""
    return 2.0 * np.arctan2(qz, qw)

def angle_diff(a1, a2):
    """Calculate the smallest difference between two angles"""
    diff = a1 - a2
    while diff > np.pi:
        diff -= 2 * np.pi
    while diff < -np.pi:
        diff += 2 * np.pi
    return diff

def calculate_rpe(est_data, ref_data, time_threshold=1.0):
    """
    Calculate Relative Pose Error (RPE) using TIME-BASED alignment.
    Iterates over sparse reference (SLAM) data to avoid many-to-one matching bias.
    RPE measures the drift between consecutive poses.
    
    Args:
        est_data: DataFrame with columns ['time', 'x', 'y', 'yaw'] for estimated trajectory
        ref_data: DataFrame with columns ['time', 'x', 'y', 'yaw'] for reference trajectory
        time_threshold: Maximum time difference (seconds) to consider a valid match
    
    Returns:
        rpe_trans_rmse, rpe_trans_mean, rpe_trans_std, rpe_trans_max,
        rpe_rot_rmse, rpe_rot_mean, rpe_rot_std, rpe_rot_max, num_pairs
    """
    if len(est_data) < 2 or len(ref_data) < 2:
        return None, None, None, None, None, None, None, None, 0
    
    trans_errors = []
    rot_errors = []
    
    # For each consecutive pair of poses in reference trajectory
    # This avoids many-to-one mapping that inflates error
    for i in range(len(ref_data) - 1):
        ref_i = ref_data.iloc[i]
        ref_j = ref_data.iloc[i + 1]
        
        # Find corresponding estimated poses by timestamp
        time_diffs_i = np.abs(est_data['time'].values - ref_i['time'])
        time_diffs_j = np.abs(est_data['time'].values - ref_j['time'])
        
        idx_i = np.argmin(time_diffs_i)
        idx_j = np.argmin(time_diffs_j)
        
        # Only use if both poses are within time threshold and different estimated indices
        if time_diffs_i[idx_i] <= time_threshold and time_diffs_j[idx_j] <= time_threshold and idx_i != idx_j:
            est_i = est_data.iloc[idx_i]
            est_j = est_data.iloc[idx_j]
            
            # Compute relative transformation in reference trajectory
            dx_ref = ref_j['x'] - ref_i['x']
            dy_ref = ref_j['y'] - ref_i['y']
            dyaw_ref = angle_diff(ref_j['yaw'], ref_i['yaw'])
            
            # Compute relative transformation in estimated trajectory
            dx_est = est_j['x'] - est_i['x']
            dy_est = est_j['y'] - est_i['y']
            dyaw_est = angle_diff(est_j['yaw'], est_i['yaw'])
            
            # Calculate errors (difference between relative motions)
            trans_error = np.sqrt((dx_est - dx_ref)**2 + (dy_est - dy_ref)**2)
            rot_error = abs(angle_diff(dyaw_est, dyaw_ref))
            
            trans_errors.append(trans_error)
            rot_errors.append(rot_error)
    
    if len(trans_errors) == 0:
        return None, None, None, None, None, None, None, None, 0
    
    trans_errors = np.array(trans_errors)
    rot_errors = np.array(rot_errors)
    
    # Calculate statistics for translation error
    rpe_trans_rmse = np.sqrt(np.mean(trans_errors**2))
    rpe_trans_mean = np.mean(trans_errors)
    rpe_trans_std = np.std(trans_errors)
    rpe_trans_max = np.max(trans_errors)
    
    # Calculate statistics for rotation error (in degrees)
    rot_errors_deg = np.rad2deg(rot_errors)
    rpe_rot_rmse = np.sqrt(np.mean(rot_errors_deg**2))
    rpe_rot_mean = np.mean(rot_errors_deg)
    rpe_rot_std = np.std(rot_errors_deg)
    rpe_rot_max = np.max(rot_errors_deg)
    
    return (rpe_trans_rmse, rpe_trans_mean, rpe_trans_std, rpe_trans_max,
            rpe_rot_rmse, rpe_rot_mean, rpe_rot_std, rpe_rot_max, len(trans_errors))

print("=" * 80)
print("TRAJECTORY ERROR ANALYSIS")
print("Reference: SLAM Pose")
print("=" * 80)

# Store results for summary table
results = []

for seq_file in sequences:
    file_path = os.path.join(result_dir, seq_file)
    seq_name = seq_file.replace('_all.csv', '')
    
    if not os.path.exists(file_path):
        print(f"\nFile not found: {seq_file}")
        continue
    
    print(f"\n{'='*80}")
    print(f"Sequence: {seq_name.upper()}")
    print(f"{'='*80}")
    
    df = pd.read_csv(file_path)
    
    # Extract reference trajectory (SLAM) with timestamps
    ref_df = df[[reference['time'], reference['x'], reference['y']]].dropna()
    ref_df.columns = ['time', 'x', 'y']
    
    if ref_df.empty:
        print(f"  No SLAM reference data available for {seq_name}")
        continue
    
    print(f"\nReference trajectory: {len(ref_df)} samples")
    print(f"\n{'-'*90}")
    print(f"{'Method':<20} {'Est Samples':<12} {'Matched':<10} {'RMSE (m)':<12} {'Mean (m)':<12} {'Std (m)':<12} {'Max (m)':<12}")
    print(f"{'-'*90}")
    
    for method in methods:
        # Extract estimated trajectory with timestamps
        est_df = df[[method['time'], method['x'], method['y']]].dropna()
        est_df.columns = ['time', 'x', 'y']
        
        if est_df.empty:
            print(f"{method['name']:<20} {'0':<12} {'0':<10} {'N/A':<12} {'N/A':<12} {'N/A':<12} {'N/A':<12}")
            continue
        
        # Calculate ATE using time-based alignment
        ate_rmse, ate_mean, ate_std, ate_max, num_matched = calculate_ate(est_df, ref_df)
        
        if ate_rmse is not None:
            print(f"{method['name']:<20} {len(est_df):<12} {num_matched:<10} {ate_rmse:<12.4f} {ate_mean:<12.4f} {ate_std:<12.4f} {ate_max:<12.4f}")
            results.append({
                'Sequence': seq_name,
                'Method': method['name'],
                'Est_Samples': len(est_df),
                'Matched_Samples': num_matched,
                'RMSE': ate_rmse,
                'Mean': ate_mean,
                'Std': ate_std,
                'Max': ate_max
            })
        else:
            print(f"{method['name']:<20} {len(est_df):<12} {'0':<10} {'No match':<12} {'N/A':<12} {'N/A':<12} {'N/A':<12}")

# Summary table
print(f"\n\n{'='*80}")
print("SUMMARY: ATE RMSE (m) by Sequence and Method")
print(f"{'='*80}")

if results:
    # Create pivot table for easy comparison
    summary_data = {}
    for res in results:
        if res['Sequence'] not in summary_data:
            summary_data[res['Sequence']] = {}
        summary_data[res['Sequence']][res['Method']] = res['RMSE']
    
    # Print header
    method_names = [m['name'] for m in methods]
    header = f"{'Sequence':<12}"
    for method_name in method_names:
        header += f"{method_name:<20}"
    print(header)
    print('-' * 80)
    
    # Print data rows
    for seq in ['s00', 's01', 's02']:
        if seq in summary_data:
            row = f"{seq:<12}"
            for method_name in method_names:
                if method_name in summary_data[seq]:
                    row += f"{summary_data[seq][method_name]:<20.4f}"
                else:
                    row += f"{'N/A':<20}"
            print(row)

print(f"\n{'='*80}")
print("Notes:")
print("  - ATE RMSE: Root Mean Square Error of position differences")
print("  - Uses TIME-BASED alignment with message header timestamps")
print("  - Iterates over sparse SLAM reference to avoid many-to-one matching bias")
print("  - Only matches within 1.0s time threshold are used")
print("  - 'Matched' shows how many reference samples had valid estimated matches")
print("  - Lower RMSE values indicate better accuracy relative to SLAM")
print("  - SLAM is used as ground truth reference for each sequence")
print(f"{'='*80}\n")

# RPE Calculation
print("\n" + "="*80)
print("RELATIVE POSE ERROR (RPE) ANALYSIS")
print("Measures local consistency between consecutive poses")
print("="*80)

rpe_results = []

for seq_file in sequences:
    file_path = os.path.join(result_dir, seq_file)
    seq_name = seq_file.replace('_all.csv', '')
    
    if not os.path.exists(file_path):
        continue
    
    print(f"\n{'='*80}")
    print(f"Sequence: {seq_name.upper()}")
    print(f"{'='*80}")
    
    df = pd.read_csv(file_path)
    
    # Extract reference trajectory with timestamps and orientation
    ref_df = df[[reference['time'], reference['x'], reference['y'], 
                 reference['qz'], reference['qw']]].dropna()
    ref_df.columns = ['time', 'x', 'y', 'qz', 'qw']
    ref_df['yaw'] = quaternion_to_yaw(ref_df['qz'], ref_df['qw'])
    
    if len(ref_df) < 2:
        print(f"  Insufficient SLAM reference data for RPE ({len(ref_df)} samples)")
        continue
    
    print(f"\nReference trajectory: {len(ref_df)} samples")
    print(f"\n{'-'*110}")
    print(f"{'Method':<20} {'Matched Pairs':<14} {'Trans RMSE':<12} {'Trans Mean':<12} {'Trans Max':<12} {'Rot RMSE(°)':<13} {'Rot Mean(°)':<13} {'Rot Max(°)':<13}")
    print(f"{'-'*110}")
    
    for method in methods:
        # Extract estimated trajectory with timestamps and orientation
        est_df = df[[method['time'], method['x'], method['y'], 
                     method['qz'], method['qw']]].dropna()
        est_df.columns = ['time', 'x', 'y', 'qz', 'qw']
        est_df['yaw'] = quaternion_to_yaw(est_df['qz'], est_df['qw'])
        
        if len(est_df) < 2:
            print(f"{method['name']:<20} {'0':<14} {'N/A':<12} {'N/A':<12} {'N/A':<12} {'N/A':<13} {'N/A':<13} {'N/A':<13}")
            continue
        
        # Calculate RPE using time-based alignment
        rpe_result = calculate_rpe(est_df, ref_df)
        
        if rpe_result[0] is not None:
            (trans_rmse, trans_mean, trans_std, trans_max,
             rot_rmse, rot_mean, rot_std, rot_max, num_pairs) = rpe_result
            
            print(f"{method['name']:<20} {num_pairs:<14} {trans_rmse:<12.4f} {trans_mean:<12.4f} {trans_max:<12.4f} {rot_rmse:<13.4f} {rot_mean:<13.4f} {rot_max:<13.4f}")
            
            rpe_results.append({
                'Sequence': seq_name,
                'Method': method['name'],
                'Num_Pairs': num_pairs,
                'Trans_RMSE': trans_rmse,
                'Trans_Mean': trans_mean,
                'Trans_Std': trans_std,
                'Trans_Max': trans_max,
                'Rot_RMSE': rot_rmse,
                'Rot_Mean': rot_mean,
                'Rot_Std': rot_std,
                'Rot_Max': rot_max
            })
        else:
            print(f"{method['name']:<20} {'0':<14} {'No match':<12} {'N/A':<12} {'N/A':<12} {'N/A':<13} {'N/A':<13} {'N/A':<13}")

# RPE Summary table
print(f"\n\n{'='*80}")
print("SUMMARY: RPE Translation RMSE (m) by Sequence and Method")
print(f"{'='*80}")

if rpe_results:
    rpe_summary_data = {}
    for res in rpe_results:
        if res['Sequence'] not in rpe_summary_data:
            rpe_summary_data[res['Sequence']] = {}
        rpe_summary_data[res['Sequence']][res['Method']] = res['Trans_RMSE']
    
    # Print header
    method_names = [m['name'] for m in methods]
    header = f"{'Sequence':<12}"
    for method_name in method_names:
        header += f"{method_name:<20}"
    print(header)
    print('-' * 80)
    
    # Print data rows
    for seq in ['s00', 's01', 's02']:
        if seq in rpe_summary_data:
            row = f"{seq:<12}"
            for method_name in method_names:
                if method_name in rpe_summary_data[seq]:
                    row += f"{rpe_summary_data[seq][method_name]:<20.4f}"
                else:
                    row += f"{'N/A':<20}"
            print(row)

print(f"\n{'='*80}")
print("Notes:")
print("  - RPE measures drift between consecutive poses (local consistency)")
print("  - Trans RMSE: Translation error between relative motions (meters)")
print("  - Rot RMSE: Rotation error between relative motions (degrees)")
print("  - Iterates over consecutive SLAM poses to avoid many-to-one bias")
print("  - Lower values indicate better local accuracy and less drift")
print("  - RPE is less affected by global drift compared to ATE")
print(f"{'='*80}\n")
