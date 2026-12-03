#!/usr/bin/env python3
import pandas as pd
import numpy as np
import argparse
import os
import sys

def main():
    parser = argparse.ArgumentParser(description='Analyze Navigation Metrics CSV')
    parser.add_argument('--csv', type=str, required=True, help='Path to metrics CSV file')
    args = parser.parse_args()

    if not os.path.exists(args.csv):
        print(f"Error: File {args.csv} not found.")
        sys.exit(1)

    try:
        df = pd.read_csv(args.csv)
    except Exception as e:
        print(f"Error reading CSV: {e}")
        sys.exit(1)

    print("\n" + "="*50)
    print(f" NAVIGATION PERFORMANCE REPORT ")
    print(f" Log File: {os.path.basename(args.csv)}")
    print("="*50)

    # 1. Mission Success
    total_goals = df['GoalID'].nunique()
    if total_goals > 0:
        succeeded = df[df['GoalStatus'] == 'SUCCEEDED']['GoalID'].nunique()
        aborted = df[df['GoalStatus'] == 'ABORTED']['GoalID'].nunique()
        success_rate = (succeeded / total_goals) * 100
        print(f"Success Rate:     {success_rate:.1f}% ({succeeded}/{total_goals} goals)")
        if aborted > 0:
            print(f"Aborted Goals:    {aborted}")
    else:
        print("Success Rate:     N/A (No goals detected)")

    # 2. Path Efficiency
    total_dist = df['PathLength_Traveled'].max()
    duration = df['TimeElapsed'].max()
    avg_speed = total_dist / duration if duration > 0 else 0.0
    print(f"Total Distance:   {total_dist:.2f} m")
    print(f"Total Time:       {duration:.1f} s")
    print(f"Average Speed:    {avg_speed:.2f} m/s")

    # 3. Energy & Smoothness
    if 'Energy_Cumulative' in df.columns:
        total_energy = df['Energy_Cumulative'].max()
        smoothness = df['Smoothness_Cost'].max()
        print(f"Total Energy:     {total_energy:.3f} units (proxy)")
        print(f"Smoothness Cost:  {smoothness:.3f} (Lower is better)")

    # 4. Safety (Clearance)
    # Filter out -1 (no obstacle detected)
    obs_clearance = df[df['Clearance_to_Obstacle'] > 0]['Clearance_to_Obstacle']
    if not obs_clearance.empty:
        print(f"Min Obs Clearance: {obs_clearance.min():.3f} m")
        print(f"Avg Obs Clearance: {obs_clearance.mean():.3f} m")

    if 'Semantic_Clearance' in df.columns:
        sem_clearance = df[df['Semantic_Clearance'] > 0]['Semantic_Clearance']
        violations = df['Semantic_Violations'].max()
        if not sem_clearance.empty:
            print(f"Min Sem Clearance: {sem_clearance.min():.3f} m")
            print(f"Avg Sem Clearance: {sem_clearance.mean():.3f} m")
        print(f"Sem Violations:    {violations} counts")

    # 5. DWB Analytics (Critics)
    print("\nCritic Average Scores (Best Trajectory):")
    critic_cols = [c for c in df.columns if c.startswith('Critic_')]
    for col in critic_cols:
        avg_val = df[col].mean()
        print(f" - {col[7:]:15}: {avg_val:.4f}")

    # 6. System Health
    print("\nTopic Average Rates:")
    rate_cols = [c for c in df.columns if c.startswith('Rate_')]
    for col in rate_cols:
        avg_rate = df[col].mean()
        print(f" - {col[5:]:10}: {avg_rate:.1f} Hz")

    print("="*50 + "\n")

if __name__ == '__main__':
    main()
