import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import os

# Set global font to Serif (Times New Roman style for Thesis)
plt.rcParams["font.family"] = "serif"
plt.rcParams["font.serif"] = ["Times New Roman"] + plt.rcParams["font.serif"]

def generate_thesis_plot():
    csv_file = 'nav_performance_results.csv'
    if not os.path.exists(csv_file):
        print(f"Error: {csv_file} not found!")
        return

    df = pd.read_csv(csv_file)
    
    # --- Statistics (Logged to Terminal Only) ---
    rmse = np.sqrt(np.mean(df['cte_error_m']**2)) * 100
    max_error = df['cte_error_m'].max() * 100
    
    print("\n" + "="*40)
    print("   THESIS NAVIGATION PERFORMANCE LOG")
    print("="*40)
    print(f"Executed Path RMSE:  {rmse:.2f} cm")
    print(f"Maximum Deviation:   {max_error:.2f} cm")
    print("="*40 + "\n")

    # --- Plotting (Restoring Original Scaling & Layout) ---
    plt.figure(figsize=(8, 8)) 
    
    # 1. Planned Path (Dashed Gray - The Reference)
    plt.plot(df['planned_x'], df['planned_y'], color='#555555', linestyle='--', 
             linewidth=1.8, label='Planned Path', alpha=0.8)

    # 2. Executed Path (Solid Red - The System Result)
    plt.plot(df['robot_x'], df['robot_y'], color='#d63031', linestyle='-', 
             linewidth=2.2, label='Executed Path')

    # 3. Start and End Symbols
    plt.scatter(df['robot_x'].iloc[0], df['robot_y'].iloc[0], 
                color='green', s=100, marker='o', label='Start Point', zorder=5)
    
    plt.scatter(df['robot_x'].iloc[-1], df['robot_y'].iloc[-1], 
                color='black', s=120, marker='X', label='End Point', zorder=5)

    # --- Thesis Formatting ---
    plt.title('Trajectory Fidelity Analysis', fontsize=18, fontweight='bold', pad=15)
    plt.xlabel('Map X (meters)', fontsize=12)
    plt.ylabel('Map Y (meters)', fontsize=12)
    
    plt.legend(loc='upper right', fontsize=11, frameon=True)
    plt.grid(True, linestyle='--', alpha=0.5)
    
    # Restore the exact original spatial scaling
    plt.axis('equal') 
    
    # Save for your Thesis
    plt.savefig('thesis_path_analysis.png', dpi=300)
    print("Graph successfully saved as 'thesis_path_analysis.png'")
    plt.show()

if __name__ == "__main__":
    generate_thesis_plot()
