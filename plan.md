
Linear Trajectory 

Vel At: 1. start_time  

pos At: start_pos, 

All: start_pos, end_pos, totalTime


Syned 2D
We need the segments 
- Direction sign

struct Segment {
  double accel;     // constant acc applied during the segment
  double duration;  // duration of the segment
  double vel_start;
  double pos_start;
};