# Published by the orchestrator to report continuous test health

std_msgs/Header header

uint32   cycle_count            # Total pick-place cycles completed
string   current_state          # FSM state name
float64[8] joint_temperatures   # Max of T_MOS/T_Rotor per joint (°C)
float64  max_temperature        # Hottest reading across all joints
float64  elapsed_hours          # Wall-clock hours since test start
float64  last_cycle_duration_s  # Duration of most recent cycle (seconds)
bool     thermal_estop_active   # True if thermal E-stop has been triggered
float64  current_payload_kg     # Active payload mass injected into dynamics
