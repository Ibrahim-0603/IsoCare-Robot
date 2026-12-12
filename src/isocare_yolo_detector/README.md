# YOLO patient-presence detector

The `yolo_detector` node serves `/patient/check_presence` and publishes annotated BGR images on
`/yolo/image`. It only considers the COCO `person` class. Put a compatible YOLOv8n weights file at
`~/.isocare/yolov8n.pt` before starting the node; it checks for the local file and never downloads
weights automatically.

## Install Python dependencies

On Ubuntu 24.04 with ROS 2 Jazzy, install a CPU build and keep NumPy on the 1.x line for Jazzy's
`cv_bridge`:

```bash
pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu --break-system-packages
pip install ultralytics "numpy<2" "opencv-python<4.12" --break-system-packages
python3 -c "import numpy, cv2, ultralytics, cv_bridge; print(numpy.__version__)"
```

The final command must succeed and print a NumPy version beginning with `1`. Place `yolov8n.pt` in
`~/.isocare/` using a trusted offline transfer before running the node.

## Build and run

Run these commands from the repository root in an Ubuntu 24.04 shell with ROS 2 Jazzy installed:

1. Build the interface and node:

   ```bash
   colcon build --packages-select isocare_interfaces isocare_yolo_detector
   ```

   Expected: both packages finish successfully; no `Failed to parse ROS package manifest` message.

2. Source the workspace and start the node:

   ```bash
   source install/setup.bash
   ros2 run isocare_yolo_detector yolo_detector
   ```

   Expected: `yolo_detector ready: /patient/check_presence, image topic /camera/image_raw,
   annotated topic /yolo/image`. A missing model is reported explicitly and makes an action goal
   return `success: false`.

3. In a second sourced shell, publish a test image (replace the path with a real image):

   ```bash
   ros2 run image_publisher image_publisher --ros-args -p filename:=/absolute/path/person.jpg -r image_raw:=/camera/image_raw
   ```

   Expected: the node publishes annotated images on `/yolo/image`, including between action goals.
   View them with an image viewer or `rqt_image_view` set to `/yolo/image`.

4. Send a presence-check goal:

   ```bash
   ros2 action send_goal /patient/check_presence isocare_interfaces/action/CheckPresence "{bed_id: 'A'}" --feedback
   ```

   Expected with a person visible in at least three consecutive processed frames:
   `success: True`, `present: True`, and `confidence` is the best confirming-frame confidence.
   With camera frames but no confirmed person, the timed result is `success: True`, `present: False`.
   With no camera frames, a missing model, or a conversion/inference error, the result has
   `success: False` and a reason. Cancellation ends as canceled.

## Camera test still required

Before using the placeholder confidence/timeout settings for the demo, test six photos captured with
a camera about 19 cm above the floor, facing a seated person: distances 0.5 m, 1.0 m, and 1.5 m,
each level and tilted upward about 20 degrees. Record whether `person` is detected and its confidence,
then send the results to Ibrahim. These physical photos and the resulting six inference checks have
not been run from this development environment.
