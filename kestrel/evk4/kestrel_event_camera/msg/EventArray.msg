# Synthetic contrast events from one pair of monochrome Gazebo samples.
# header.stamp is the interval start; end_stamp is the current image's sim time.
# header.frame_id names the co-located camera calibration frame.
std_msgs/Header header
builtin_interfaces/Time end_stamp
uint16 width
uint16 height

# Four parallel arrays; pixel (0,0) is top left. An event's sim time is
# header.stamp + dt_ns[i]. Empty arrays are valid (including still scenes).
uint16[] x
uint16[] y
uint8[] polarity  # 1 = ON (brighter), 0 = OFF (darker)
uint32[] dt_ns
bool truncated  # more threshold crossings than max_events in this interval
bool reset      # reference initialized/reinitialized; start == end, no events

# Local to this converter process, NOT the renderer's frame counter or clock.
# sample_index counts GZ image callbacks starting at 1 (including invalid input).
# Use differences in arrival_elapsed_ns to measure input rate in wall time.
uint64 sample_index
uint64 arrival_elapsed_ns
