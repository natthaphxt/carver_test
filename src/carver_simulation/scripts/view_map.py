#!/usr/bin/env python3
"""
Visualize the LiDAR map saved as PCD file
"""
import open3d as o3d
import numpy as np


def main():
    # Load the map
    pcd = o3d.io.read_point_cloud("/home/natthaphxt/carver_ws/map.pcd")

    print(f"Loaded {len(pcd.points)} points")

    # Paint all points red
    pcd.paint_uniform_color([1.0, 0, 0])  # RGB: Red

    # Create visualizer
    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name="LiDAR Map")
    vis.add_geometry(pcd)

    # Set rendering options
    opt = vis.get_render_option()
    opt.background_color = np.array([0, 0, 0])  # Black background
    opt.point_size = 1.0  # Adjust point size

    # Show the map (you can rotate with mouse, save with Ctrl+P for screenshot)
    vis.run()
    vis.destroy_window()


if __name__ == "__main__":
    main()
