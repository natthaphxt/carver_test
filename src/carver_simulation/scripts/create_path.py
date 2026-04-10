#!/usr/bin/env python3
"""
Interactive path creator for your SLAM map.
Click on the map to create waypoints, press 'Enter' when done.
"""
import open3d as o3d
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import pickle
import json


class PathCreator:
    def __init__(self, map_file):
        # Load the map
        self.pcd = o3d.io.read_point_cloud(map_file)
        self.points = np.asarray(self.pcd.points)
        print(f"Loaded {len(self.points)} points from map")

        # Path waypoints
        self.waypoints = []

    def create_2d_view(self):
        """Create top-down (XY) view of the map"""
        fig, self.ax = plt.subplots(figsize=(12, 10))

        # Plot point cloud from top view (X-Y plane)
        self.ax.scatter(
            self.points[:, 0], self.points[:, 1], c="gray", s=0.1, alpha=0.5
        )

        self.ax.set_xlabel("X (meters)")
        self.ax.set_ylabel("Y (meters)")
        self.ax.set_title("Click to create path waypoints. Press Enter when done.")
        self.ax.grid(True)
        self.ax.axis("equal")

        # Store the line object for updating
        (self.path_line,) = self.ax.plot([], [], "r-o", linewidth=2, markersize=8)
        self.waypoint_texts = []

        # Connect mouse click event
        self.cid = fig.canvas.mpl_connect("button_press_event", self.on_click)
        self.kid = fig.canvas.mpl_connect("key_press_event", self.on_key)

        plt.show()

    def on_click(self, event):
        """Handle mouse click to add waypoint"""
        if event.inaxes != self.ax:
            return

        if event.button == 1:  # Left click
            x, y = event.xdata, event.ydata

            # Estimate Z from nearby points
            z = 0.0

            self.waypoints.append([x, y, z])
            print(f"Added waypoint {len(self.waypoints)}: ({x:.2f}, {y:.2f}, {z:.2f})")

            # Update the plot
            self.update_path_plot()

        elif event.button == 3:  # Right click - remove last waypoint
            if self.waypoints:
                removed = self.waypoints.pop()
                print(
                    f"Removed waypoint: ({removed[0]:.2f}, {removed[1]:.2f}, {removed[2]:.2f})"
                )
                self.update_path_plot()

    def update_path_plot(self):
        """Update the path visualization"""
        if len(self.waypoints) > 0:
            wp_array = np.array(self.waypoints)
            self.path_line.set_data(wp_array[:, 0], wp_array[:, 1])

            # Remove old text labels
            for txt in self.waypoint_texts:
                txt.remove()
            self.waypoint_texts = []

            # Add waypoint numbers
            for i, wp in enumerate(self.waypoints):
                txt = self.ax.text(
                    wp[0], wp[1], str(i), fontsize=10, color="blue", weight="bold"
                )
                self.waypoint_texts.append(txt)
        else:
            self.path_line.set_data([], [])

        plt.draw()

    def on_key(self, event):
        """Handle keyboard events"""
        if event.key == "enter":
            print(f"\nPath creation complete! Total waypoints: {len(self.waypoints)}")
            plt.close()
        elif event.key == "escape":
            print("\nPath creation cancelled.")
            self.waypoints = []
            plt.close()

    def save_path(
        self, filename_json="path_waypoints.json", filename_pkl="path_waypoints.pkl"
    ):
        """Save the path to files"""
        if not self.waypoints:
            print("No waypoints to save!")
            return

        # Save as JSON
        path_data = {"waypoints": self.waypoints, "num_waypoints": len(self.waypoints)}
        with open(filename_json, "w") as f:
            json.dump(path_data, f, indent=2)
        print(f"Saved path to {filename_json}")

        # Save as pickle (for easy loading in Python)
        with open(filename_pkl, "wb") as f:
            pickle.dump(self.waypoints, f)
        print(f"Saved path to {filename_pkl}")

        return self.waypoints


if __name__ == "__main__":
    # Update this path to your map file
    MAP_FILE = "/home/natthaphxt/carver_ws/map.pcd"

    creator = PathCreator(MAP_FILE)
    creator.create_2d_view()

    if creator.waypoints:
        # Save the path
        creator.save_path()

        # Print summary
        print("\n=== Path Summary ===")
        for i, wp in enumerate(creator.waypoints):
            print(f"Waypoint {i}: x={wp[0]:.3f}, y={wp[1]:.3f}, z={wp[2]:.3f}")
