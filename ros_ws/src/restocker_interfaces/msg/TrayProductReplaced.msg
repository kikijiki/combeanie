# CMB-117B. A tray product is being turned and set down elsewhere (/turn_replace_product), so the
# identity duty keeps naming it at its new pose. Published by the tray survey: once when the action
# reports the product released (is_final = false; origin is where it stood, expect_within_m bounds where it
# may now be found), and once with the result (is_final = true; placed is where it was set down, or origin
# when it did not move).
std_msgs/Header header
string source_object_id
geometry_msgs/Point origin
geometry_msgs/Point placed
float64 expect_within_m
# CMB-117B staging. When positive, the product is being set down at placed, possibly far from origin: the
# identity duty searches only within this radius of placed (HandleAssigner.expect_at), not around origin.
float64 placed_tolerance_m
bool is_final
