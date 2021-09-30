This is a minimal demo of the "jitter bug" plaguing some ROS programs I've seen.

To run it, do:
```
roscore
rviz -d jitter.rviz
./jitter_node.py
```

The problem is visible in RViz, where the marker jitters around and seems to lag behind the TF.

It is uncertain whether the issue resides in the node, TF, or RViz.

This issue has manifested under all the following variations:

- Using ROS Kinetic on Ubuntu 16 or ROS Melodic on Ubuntu 18
- Using TF1 or TF2
- Using roscpp or rospy
- Using two different computers
- Changing the `rate.freq` to any value (e.g. 30, 120, 200, 500, ...) ; the issue will look different but still be there
- Changing the `pub.queue_size` to any value (e.g. 0, 1, 10, 100, ...)
- Changing the `topspeed` to many values, though the slower it goes the less the issue is visible
- Changing the order of the calls to `output_tf` and `output_mk` ; the issue will look different but still be there
- Changing the RViz framerate and grid appearance
- Changing the location of the `rate.sleep` call
- Publishing the tf and marker with the exact same timestamp or their own timestamps
- Publishing the marker in `world` frame with position `pos` or publishing it in `body` frame with position zero

If you have the marker publishing in `world` frame you can look at `rqt_plot /box/pose/position/x` and see slight jumps there too, but it is uncertain if these are the same as what's seen in RViz.
