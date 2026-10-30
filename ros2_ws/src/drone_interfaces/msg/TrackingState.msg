std_msgs/Header header


uint8 SEARCHING=0	# drone is SEARCHING for target
uint8 TRACKING=1	# drone is TRACKING the target (locked-on)
uint8 LOST=2 		# done has lost the target
uint8 GOING_HOME=3
uint8 LANDING=4

uint8 state # field which carries one of the above possible current states the drone can find itself in
