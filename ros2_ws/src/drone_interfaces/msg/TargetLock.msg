std_msgs/Header header #stamp: capture time of the camera image this decision was made on (sim time). frame_id: copied from that image (camera_link)

bool target_locked  #true: target detected (not touching the image border) within the last LOST timeout. false: LOST, or not seen yet (default)