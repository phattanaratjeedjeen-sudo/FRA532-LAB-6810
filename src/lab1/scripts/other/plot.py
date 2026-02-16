#!/usr/bin/env python3

import pandas as pd
import matplotlib.pyplot as plt
import os
from matplotlib.lines import Line2D
import numpy as np

# # Setup directories
# script_dir = os.path.dirname(os.path.abspath(__file__))
# workspace_dir = os.path.join(script_dir, '..', '..', '..')
# result_dir = os.path.join(workspace_dir, 'result')
# csv_files = ['s00_all.csv', 's01_all.csv', 's02_all.csv']

# # Define the 4 methods and their specific CSV columns
# methods = [
#     {'name': 'Wheel Odometry', 'x': '/wheel/odom/pose/pose/position/x', 'y': '/wheel/odom/pose/pose/position/y'},
#     {'name': 'EKF Odometry',   'x': '/ekf/odom/pose/pose/position/x',   'y': '/ekf/odom/pose/pose/position/y'},
#     {'name': 'ICP Odometry',   'x': '/icp/odom/pose/pose/position/x',   'y': '/icp/odom/pose/pose/position/y'},
#     {'name': 'SLAM', 'x': '/pose/pose/pose/position/x',      'y': '/pose/pose/pose/position/y'}
# ]

# # Create a 2x2 grid of subplots
# fig, axes = plt.subplots(2, 2, figsize=(16, 12))
# axes = axes.flatten() # Flatten to 1D array for easy iteration

# for m_idx, method in enumerate(methods):
#     ax = axes[m_idx]
    
#     for i, csv_file in enumerate(csv_files):
#         file_path = os.path.join(result_dir, csv_file)
#         if not os.path.exists(file_path):
#             continue
            
#         df = pd.read_csv(file_path)
        
#         # --- FIX: Drop empty rows for THIS SPECIFIC method only ---
#         data = df[[method['x'], method['y']]].dropna()
        
#         # Filter out static zeros (prevents starburst back to origin)
#         data = data[(data != 0).any(axis=1) | (data.index == data.index[0])]
        
#         if data.empty:
#             continue
            
#         x_data = data[method['x']]
#         y_data = data[method['y']]
        
#         seq_label = csv_file.replace('_all.csv', '')
        
#         # Plot continuous trajectory
#         ax.plot(x_data, y_data, label=seq_label, linewidth=1.5, zorder=i)
        
#         # Mark Start (Green) and End (Red)
#         ax.plot(x_data.iloc[0], y_data.iloc[0], 'go', markersize=6, markeredgecolor='black')
#         ax.plot(x_data.iloc[-1], y_data.iloc[-1], 'rs', markersize=6, markeredgecolor='black')

#     # Subplot formatting
#     ax.set_title(method['name'], fontsize=14, fontweight='bold')
#     ax.set_xlabel('x (m)')
#     ax.set_ylabel('y (m)')
#     ax.grid(True, linestyle='--', alpha=0.6)
#     ax.axis('equal') # Keep geometry accurate
#     ax.legend(loc='best', fontsize=9)

# plt.suptitle('Trajectory Comparison: Accuracy, Drift, and Robustness', fontsize=18)
# plt.tight_layout(rect=[0, 0.03, 1, 0.95])
# plt.show()



##########################################
# Setup directories
# script_dir = os.path.dirname(os.path.abspath(__file__))
# workspace_dir = os.path.join(script_dir, '..', '..', '..')
# result_dir = os.path.join(workspace_dir, 'result')

# # Define sequences
# sequences = [
#     {'file': 's00_all.csv', 'title': 'Sequence 00 - Empty Hallway'},
#     {'file': 's01_all.csv', 'title': 'Sequence 01 - Non-Empty Hallway with Sharp Turns'},
#     {'file': 's02_all.csv', 'title': 'Sequence 02 - Non-Empty Hallway with Non-Aggressive Motion'}
# ]

# # Define the 4 methods
# methods = [
#     {'name': 'Wheel', 'x': '/wheel/odom/pose/pose/position/x', 'y': '/wheel/odom/pose/pose/position/y', 'color': 'C0'},
#     {'name': 'EKF', 'x': '/ekf/odom/pose/pose/position/x', 'y': '/ekf/odom/pose/pose/position/y', 'color': 'C1'},
#     {'name': 'ICP', 'x': '/icp/odom/pose/pose/position/x', 'y': '/icp/odom/pose/pose/position/y', 'color': 'C2'},
#     {'name': 'SLAM', 'x': '/pose/pose/pose/position/x', 'y': '/pose/pose/pose/position/y', 'color': 'C3'}
# ]

# # Create 1x3 subplots (3 columns for 3 sequences)
# fig, axes = plt.subplots(1, 3, figsize=(20, 6))

# for seq_idx, seq in enumerate(sequences):
#     ax = axes[seq_idx]
#     file_path = os.path.join(result_dir, seq['file'])
    
#     if not os.path.exists(file_path):
#         ax.text(0.5, 0.5, f"File not found:\n{seq['file']}", 
#                 ha='center', va='center', transform=ax.transAxes)
#         continue
    
#     df = pd.read_csv(file_path)
    
#     for method in methods:
#         # Extract and clean data for this method
#         data = df[[method['x'], method['y']]].dropna()
        
#         # Filter out static zeros (prevents artifacts)
#         data = data[(data != 0).any(axis=1) | (data.index == data.index[0])]
        
#         if data.empty:
#             continue
        
#         x_data = data[method['x']]
#         y_data = data[method['y']]
        
#         # Plot trajectory
#         ax.plot(x_data, y_data, label=method['name'], linewidth=2, color=method['color'])
        
#         # Mark Start (Green circle) and End (Red square)
#         ax.plot(x_data.iloc[0], y_data.iloc[0], 'o', color=method['color'], 
#                 markersize=8, markeredgecolor='black', markeredgewidth=1.5)
#         ax.plot(x_data.iloc[-1], y_data.iloc[-1], 's', color=method['color'], 
#                 markersize=8, markeredgecolor='black', markeredgewidth=1.5)
    
#     # Subplot formatting
#     ax.set_title(seq['title'], fontsize=12, fontweight='bold')
#     ax.set_xlabel('x (m)', fontsize=11)
#     ax.set_ylabel('y (m)', fontsize=11)
#     ax.grid(True, linestyle='--', alpha=0.6)
#     ax.axis('equal')
#     ax.legend(loc='best', fontsize=10)

# # Main title
# plt.suptitle('Odometry Method Comparison by Sequence', fontsize=16, fontweight='bold')
# plt.tight_layout(rect=[0, 0, 1, 0.96])
# plt.show()



##########################################
# Setup directories
script_dir = os.path.dirname(os.path.abspath(__file__))
workspace_dir = os.path.join(script_dir, '..', '..', '..')
result_dir = os.path.join(workspace_dir, 'result')

# Define sequences
sequences = [
    {'file': 's00_all.csv', 'name': 'Sequence 00'},
    {'file': 's01_all.csv', 'name': 'Sequence 01'},
    {'file': 's02_all.csv', 'name': 'Sequence 02'}
]

# Define the 4 methods with x, y, and yaw columns
methods = [
    {
        'name': 'Wheel',
        'x': '/wheel/odom/pose/pose/position/x',
        'y': '/wheel/odom/pose/pose/position/y',
        'yaw': '/wheel/odom/pose/pose/orientation/yaw',
        'color': 'C0'
    },
    {
        'name': 'EKF',
        'x': '/ekf/odom/pose/pose/position/x',
        'y': '/ekf/odom/pose/pose/position/y',
        'yaw': '/ekf/odom/pose/pose/orientation/yaw',
        'color': 'C1'
    },
    {
        'name': 'ICP',
        'x': '/icp/odom/pose/pose/position/x',
        'y': '/icp/odom/pose/pose/position/y',
        'yaw': '/icp/odom/pose/pose/orientation/yaw',
        'color': 'C2'
    },
    {
        'name': 'SLAM',
        'x': '/pose/pose/pose/position/x',
        'y': '/pose/pose/pose/position/y',
        'yaw': 'slam/yaw',
        'color': 'C3'
    }
]

# Process each sequence
for seq in sequences:
    file_path = os.path.join(result_dir, seq['file'])
    
    if not os.path.exists(file_path):
        print(f"File not found: {seq['file']}")
        continue
    
    df = pd.read_csv(file_path)
    
    # Create figure with 3 subplots (vertically stacked)
    fig, axes = plt.subplots(3, 1, figsize=(14, 10))
    
    # Plot each method
    for method in methods:
        # Extract x data
        x_data = df[method['x']].dropna()
        x_time = x_data.index
        
        # Extract y data
        y_data = df[method['y']].dropna()
        y_time = y_data.index
        
        # Extract yaw data
        yaw_data = df[method['yaw']].dropna()
        yaw_time = yaw_data.index
        
        # Plot x position vs time
        axes[0].plot(x_time, x_data, label=method['name'], linewidth=2, color=method['color'])
        
        # Plot y position vs time
        axes[1].plot(y_time, y_data, label=method['name'], linewidth=2, color=method['color'])
        
        # Plot yaw vs time (convert to degrees for readability)
        axes[2].plot(yaw_time, np.rad2deg(yaw_data), label=method['name'], linewidth=2, color=method['color'])
    
    # Format subplot 1 (X position)
    axes[0].set_ylabel('X Position (m)', fontsize=11)
    axes[0].grid(True, linestyle='--', alpha=0.6)
    axes[0].legend(loc='best', fontsize=10)
    axes[0].set_title(f'{seq["name"]} - Position and Orientation Over Time', fontsize=13, fontweight='bold')
    
    # Format subplot 2 (Y position)
    axes[1].set_ylabel('Y Position (m)', fontsize=11)
    axes[1].grid(True, linestyle='--', alpha=0.6)
    axes[1].legend(loc='best', fontsize=10)
    
    # Format subplot 3 (Yaw)
    axes[2].set_xlabel('Sample Index', fontsize=11)
    axes[2].set_ylabel('Yaw (degrees)', fontsize=11)
    axes[2].grid(True, linestyle='--', alpha=0.6)
    axes[2].legend(loc='best', fontsize=10)
    
    plt.tight_layout()

plt.show()