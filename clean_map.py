#!/usr/bin/env python3
import open3d as o3d
import numpy as np

print("Loading map...")
pcd = o3d.io.read_point_cloud("/home/natthaphxt/carver_ws/map.pcd")
points = np.asarray(pcd.points)
print(f"Original: {len(points)} points")

# Remove invalid points
mask = np.isfinite(points).all(axis=1)
points = points[mask]
print(f"After NaN removal: {len(points)}")

# Remove extreme Z values
mask = np.abs(points[:, 2]) < 5.0
points = points[mask]
print(f"After Z filtering: {len(points)}")

# Create clean cloud
pcd_clean = o3d.geometry.PointCloud()
pcd_clean.points = o3d.utility.Vector3dVector(points)

# Remove statistical outliers
pcd_clean, _ = pcd_clean.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)
print(f"After outlier removal: {len(pcd_clean.points)}")

# Downsample aggressively
pcd_down = pcd_clean.voxel_down_sample(voxel_size=0.2)
print(f"After downsampling: {len(pcd_down.points)}")

# Save
o3d.io.write_point_cloud("/home/natthaphxt/carver_ws/map_clean.pcd", pcd_down)
print("✓ Saved: map_clean.pcd")
