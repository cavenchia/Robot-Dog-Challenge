# A camera detection (e.g. YOLO) of an obstacle, as a bearing range in the camera's view.
# obstacle_detector uses it to label geometric clusters that fall inside the bearing range.
std_msgs/Header header          # frame_id = camera frame the bearings are measured in (x forward)
string label                    # obstacle type name, must match obstacles.yaml
float32 bearing_left            # rad, left edge of the box (positive = left)
float32 bearing_right           # rad, right edge of the box
float32 confidence
