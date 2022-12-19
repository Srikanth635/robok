from robokudo.semantic_map import SemanticMapEntry, BaseSemanticMap


class SemanticMap(BaseSemanticMap):
    def __init__(self):
        super().__init__()

        # SEMANTIC MAP ENTRIES BEGIN
        semantic_map_entries = [
            SemanticMapEntry(name="kitchen_island", frame_id="map", type="CounterTop",
                             position_x=0.5, position_y=1.0, position_z=0.2,
                             orientation_x=0, orientation_y=0, orientation_z=0, orientation_w=1,
                             x_size=0.4, y_size=0.5, z_size=0.2),
            SemanticMapEntry(name="kitchen_counter", frame_id="map", type="CounterTop",
                             position_x=0.9, position_y=1.0, position_z=0.2,
                             orientation_x=0, orientation_y=0, orientation_z=0, orientation_w=1,
                             x_size=0.2, y_size=0.2, z_size=0.2),
        ]
        # SEMANTIC MAP ENTRIES END

        self.add_entries(semantic_map_entries)
