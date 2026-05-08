import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import os

# Academic font settings for IOE Thesis
plt.rcParams["font.family"] = "serif"
plt.rcParams["font.serif"] = ["Times New Roman"] + plt.rcParams["font.serif"]

def plot_trajectory_and_final_metrics():
    csv_file = "trajectory_results.csv"
    if not os.path.exists(csv_file):
        print(f"Error: {csv_file} not found!")
        return

    df = pd.read_csv(csv_file)

    # Plot trajectories
    plt.figure(figsize=(10, 10))
    
    # Slam pose trajectory (Ground Truth) - NOW SOLID '-'
    plt.plot(df['map_x'], df['map_y'], 
             linestyle='-', linewidth=3.0, color='#1f77b4', 
             label='Slam Corrected Pose Trajectory', zorder=3)
    
    # Raw Odometry pose trajectory (Drifted) - SOLID '-'
    # We use a slightly thinner line and minor alpha to distinguish it from SLAM
    plt.plot(df['odom_x'], df['odom_y'], 
             linestyle='-', linewidth=2.0, color='#ff7f0e', alpha=0.8,
             label='Raw Odometry Pose Trajectory', zorder=2)
    
    # Markers (High zorder to stay on top of lines)
    plt.scatter(df['map_x'].iloc[0], df['map_y'].iloc[0], 
                s=130, marker='o', color='green', edgecolors='black', 
                label='Start Point', zorder=5)
    
    plt.scatter(df['map_x'].iloc[-1], df['map_y'].iloc[-1], 
                s=160, marker='X', color='black', edgecolors='black', 
                label='End Point', zorder=5)

    # Titles and Axis Labels
    plt.title("Comparison of SLAM-Corrected Pose and Raw Odometry Pose", 
              fontsize=16, fontweight='bold', pad=20)
    plt.xlabel("Map X (m)", fontsize=12)
    plt.ylabel("Map Y (m)", fontsize=12)
    
    plt.legend(loc='upper right', fontsize=11, shadow=True)
    plt.grid(True, linestyle=':', alpha=0.6)
    plt.axis('equal')
    
    plt.tight_layout()
    plt.savefig("localization_performance.png", dpi=300)
    plt.show()

    # Metrics Calculation
    final_ate = np.sqrt((df['map_x'].iloc[-1] - df['odom_x'].iloc[-1])**2 +
                        (df['map_y'].iloc[-1] - df['odom_y'].iloc[-1])**2)

    total_map_dist = np.sum(np.sqrt(np.diff(df['map_x'])**2 + np.diff(df['map_y'])**2))
    total_odom_dist = np.sum(np.sqrt(np.diff(df['odom_x'])**2 + np.diff(df['odom_y'])**2))

    print("\n" + "="*45)
    print("      LOCALIZATION PERFORMANCE METRICS")
    print("="*45)
    print(f"Final Absolute Trajectory Error (ATE): {final_ate*100:.2f} cm")
    print(f"Total SLAM Traversed Distance:         {total_map_dist:.3f} m")
    print(f"Total Odom Traversed Distance:         {total_odom_dist:.3f} m")
    print(f"Relative Odometry Drift:               {((total_odom_dist/total_map_dist)-1)*100:.2f} %")
    print("="*45 + "\n")

if __name__ == "__main__":
    plot_trajectory_and_final_metrics()
