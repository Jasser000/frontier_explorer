# Current state of frontier_explorer, published on ~/status.

uint8 IDLE=0            # waiting for a start request
uint8 EXPLORING=1       # choosing the next frontier
uint8 NAVIGATING=2      # driving to a frontier
uint8 PAUSED=3          # paused by the user; blacklist is kept
uint8 RETURNING_HOME=4  # exploration done, driving back to the start pose
uint8 FINISHED=5        # no frontier left

std_msgs/Header header
uint8 state

uint32 frontier_count           # reachable, not blacklisted frontiers in the last search
uint32 blacklisted_count        # goals that failed and will not be retried
geometry_msgs/Point current_goal
float32 known_area              # free + occupied area of the map [m^2]
builtin_interfaces/Duration elapsed  # time since exploration started
