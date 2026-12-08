std_msgs/Header header
string state            # IDLE INIT TO_TREES PICK RETURN DEPOSIT DONE STOPPED
string detail
float32 elapsed
string abort_reason
int32 score_estimate
uint16 held_ripe
uint16 held_overripe
uint16 deposited_ripe
uint16 deposited_overripe
string status_json      # full MissionCore.status()
