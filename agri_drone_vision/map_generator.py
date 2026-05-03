import json
import time
import os

class GeoMapLogger:
    def __init__(self, filename='weed_map.geojson', save_interval=10):
        """
        Initializes the GeoJSON map generator.
        
        Args:
            filename (str): Name of the output GeoJSON file.
            save_interval (int): Time in seconds between disk saves.
        """
        self.filename = filename
        self.save_interval = save_interval
        self.features = []
        self.last_save_time = time.time()
        
        # Load existing map to append to it if the drone was restarted mid-flight
        if os.path.exists(self.filename):
            try:
                with open(self.filename, 'r') as f:
                    data = json.load(f)
                    if 'features' in data:
                        self.features = data['features']
            except Exception:
                pass

    def add_target(self, target_lat, target_lon, class_name):
        """
        Adds a dynamically calculated GPS coordinate as a GeoJSON Feature.
        """
        feature = {
            "type": "Feature",
            "geometry": {
                "type": "Point",
                # GeoJSON standard requires [longitude, latitude]
                "coordinates": [target_lon, target_lat]
            },
            "properties": {
                "class_name": class_name,
                "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ")
            }
        }
        self.features.append(feature)
        
        # Periodically save safely to disk to prevent data loss from drone crashes/power loss
        current_time = time.time()
        if current_time - self.last_save_time >= self.save_interval:
            self.save_to_disk()
            self.last_save_time = current_time

    def save_to_disk(self):
        """
        Writes the current FeatureCollection securely to the disk.
        Uses a temporary file to avoid corruption during mid-write power failures.
        """
        geojson_data = {
            "type": "FeatureCollection",
            "features": self.features
        }
        
        temp_filename = self.filename + ".tmp"
        try:
            # Write to temporary file
            with open(temp_filename, 'w') as f:
                json.dump(geojson_data, f, indent=4)
                
            # Atomic rename to overwrite the actual file safely
            os.replace(temp_filename, self.filename)
        except Exception as e:
            print(f"Error saving GeoJSON map to disk: {e}")
            
    def __del__(self):
        # Fallback to ensure it saves when the object is destroyed
        self.save_to_disk()
