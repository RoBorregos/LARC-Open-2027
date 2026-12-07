# Mechanism targets by PHYSICAL name. Sorting (which door = which box) lives only in
# config/sorting.yaml + larc_core.sorting; nothing below is inverted anywhere.
std_msgs/Header header
string elevator         # '' (no change) | up | down | stop
bool intake_upper
bool intake_lower
string separator        # neutral | left | right
bool door_benefit1
bool door_benefit2
