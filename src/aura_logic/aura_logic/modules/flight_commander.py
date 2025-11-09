"""
FlightCommandGenerator Module
Translates high-level intentions into specific FlightCommand messages
for the aura_pixhawk node.
"""

# Import your custom message
from aura_interfaces.msg import FlightCommand

class FlightCommandGenerator:
    """
    Encapsulates the creation of FlightCommand messages.
    All drone commands (move, hover, land) should be generated here.
    """
    
    # --- Define Command Types ---
    # These constants should match the definitions expected
    # by your aura_pixhawk node.
    CMD_TYPE_MOVE = 1      # Go to a waypoint
    CMD_TYPE_HOVER = 2     # Hover at a specific GPS location
    CMD_TYPE_LAND = 3      # Initiate landing sequence
    CMD_TYPE_TAKEOFF = 4   # Initiate takeoff sequence

    def __init__(self, logger):
        self.logger = logger
        self.logger.info("Flight Commander module initialized.")
        
    def _create_base_command(self):
        """Internal helper to create a default command message."""
        command = FlightCommand()
        # Set defaults that mean "no command" or "safe"
        command.command_type = 0  # 0 for 'None' or 'Hold'
        command.lat = 0.0
        command.lon = 0.0
        command.alt = 0.0  # Use 0.0 for alt, heading to mean 'not set'
        command.heading = -1.0 # -1.0 for 'auto' or 'not set'
        return command

    def generate_move_command(self, waypoint, target_altitude, target_heading=-1.0):
        """
        Creates a command to move to a specific GPS waypoint.

        :param waypoint: A tuple (latitude, longitude)
        :param target_altitude: Target altitude (e.g., meters AMSL or AGL)
        :param target_heading: Desired heading (degrees, or -1.0 for auto)
        :return: aura_interfaces.msg.FlightCommand
        """
        command = self._create_base_command()
        command.command_type = self.CMD_TYPE_MOVE
        command.lat = waypoint[0]
        command.lon = waypoint[1]
        command.alt = target_altitude
        command.heading = target_heading
        
        return command

    def generate_hover_command(self, gps_location, hover_altitude, target_heading=-1.0):
        """
        Creates a command to hover/loiter at a specific GPS location.

        :param gps_location: A tuple (latitude, longitude)
        :param hover_altitude: Altitude to hover at
        :param target_heading: Desired heading (or -1.0 for auto)
        :return: aura_interfaces.msg.FlightCommand
        """
        command = self._create_base_command()
        command.command_type = self.CMD_TYPE_HOVER
        command.lat = gps_location[0]
        command.lon = gps_location[1]
        command.alt = hover_altitude
        command.heading = target_heading
        
        return command

    def generate_emergency_land_command(self):
        """
        Creates a command to land at the current position immediately.
        
        :return: aura_interfaces.msg.FlightCommand
        """
        command = self._create_base_command()
        command.command_type = self.CMD_TYPE_LAND
        # lat, lon, alt are 0.0, assuming the pixhawk_node
        # interprets LAND as "land at current location".
        
        return command
