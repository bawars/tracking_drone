std_msgs/Header header
sensor_msgs/RegionOfInterest[] rois # every usable person box in one image; the estimator picks the target by position
float32[] confidences # one per box, same order: [0(=no conf),1(=max. confi)]
